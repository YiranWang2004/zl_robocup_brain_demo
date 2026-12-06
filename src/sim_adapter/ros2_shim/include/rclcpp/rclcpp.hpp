#pragma once
// =============================================================================
// In-process rclcpp shim (NO ROS2 / NO DDS).
//
// Provides the subset of the rclcpp API that robocup_demo's `brain` (and the
// robot I/O interfaces) actually uses, backed by a single-process pub/sub
// broker. This lets brain/behavior/locator source compile UNCHANGED while the
// final client links to zero ROS2 libraries -- so it bundles into one ELF with
// only libonnxruntime / libyaml-cpp / libstdc++ (see build_binary.sh).
//
// Design:
//   * Topics are process-global. Publisher<T>::publish() copies the message and
//     enqueues delivery to every Subscription<T> on that topic.
//   * A SingleThreadedExecutor drains the queue on one thread, so subscription
//     callbacks are serialized -- matching the original SingleThreadedExecutor.
//   * Parameters are backed by a yaml-cpp-loaded key/value store (dotted keys).
//   * Time is wall-clock by default (brain assumes real-time); a sim-time hook
//     is provided for the future.
// =============================================================================

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <variant>
#include <vector>

// Standard headers that real rclcpp/*.hpp pull in transitively and that some
// robocup_demo headers (e.g. utils/print.h, brain_data.h) rely on being present
// without including themselves. Provide them here so brain compiles unchanged.
#include <algorithm>
#include <array>
#include <cstdarg>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>

#include "builtin_interfaces/msg/time.hpp"
#include "builtin_interfaces/msg/duration.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"

// rcl clock types are global C enums in real rcl; brain uses them unqualified
// (e.g. rclcpp::Time(sec, nsec, RCL_ROS_TIME)).
enum rcl_clock_type_t {
    RCL_CLOCK_UNINITIALIZED = 0,
    RCL_ROS_TIME = 1,
    RCL_SYSTEM_TIME = 2,
    RCL_STEADY_TIME = 3
};

namespace rclcpp {

// ---------------------------------------------------------------------------
// Time / Duration / Clock
// ---------------------------------------------------------------------------
using ClockType = ::rcl_clock_type_t;

class Duration {
public:
    Duration() = default;
    Duration(int32_t sec, uint32_t nanosec) : ns_(int64_t(sec) * 1000000000LL + nanosec) {}
    explicit Duration(std::chrono::nanoseconds d) : ns_(d.count()) {}
    static Duration from_seconds(double s) { return Duration(std::chrono::nanoseconds(int64_t(s * 1e9))); }
    static Duration from_nanoseconds(int64_t ns) { return Duration(std::chrono::nanoseconds(ns)); }
    int64_t nanoseconds() const { return ns_; }
    double seconds() const { return double(ns_) / 1e9; }
    // Implicit conversion so `marker.lifetime = rclcpp::Duration::from_seconds(x);` works.
    operator builtin_interfaces::msg::Duration() const {
        builtin_interfaces::msg::Duration d;
        d.sec = static_cast<int32_t>(ns_ / 1000000000LL);
        d.nanosec = static_cast<uint32_t>(((ns_ % 1000000000LL) + 1000000000LL) % 1000000000LL);
        return d;
    }
    Duration operator+(const Duration& o) const { return from_nanoseconds(ns_ + o.ns_); }
    Duration operator-(const Duration& o) const { return from_nanoseconds(ns_ - o.ns_); }
    bool operator<(const Duration& o) const { return ns_ < o.ns_; }
    bool operator>(const Duration& o) const { return ns_ > o.ns_; }
    bool operator<=(const Duration& o) const { return ns_ <= o.ns_; }
    bool operator>=(const Duration& o) const { return ns_ >= o.ns_; }

private:
    int64_t ns_ = 0;
};

class Time {
public:
    Time() = default;
    explicit Time(int64_t nanoseconds, ClockType = RCL_ROS_TIME) : ns_(nanoseconds) {}
    Time(int32_t sec, uint32_t nanosec, ClockType = RCL_ROS_TIME)
        : ns_(int64_t(sec) * 1000000000LL + nanosec) {}
    // Construct from a builtin_interfaces Time (message header stamp).
    Time(const builtin_interfaces::msg::Time& t) : ns_(int64_t(t.sec) * 1000000000LL + t.nanosec) {}

    int64_t nanoseconds() const { return ns_; }
    double seconds() const { return double(ns_) / 1e9; }
    ClockType get_clock_type() const { return RCL_ROS_TIME; }

    // Implicit conversion so `header.stamp = node->now();` works.
    operator builtin_interfaces::msg::Time() const {
        builtin_interfaces::msg::Time t;
        t.sec = static_cast<int32_t>(ns_ / 1000000000LL);
        t.nanosec = static_cast<uint32_t>(ns_ % 1000000000LL);
        return t;
    }

    Time operator+(const Duration& d) const { return Time(ns_ + d.nanoseconds()); }
    Time operator-(const Duration& d) const { return Time(ns_ - d.nanoseconds()); }
    Time& operator+=(const Duration& d) { ns_ += d.nanoseconds(); return *this; }
    Time& operator-=(const Duration& d) { ns_ -= d.nanoseconds(); return *this; }
    Duration operator-(const Time& o) const { return Duration::from_nanoseconds(ns_ - o.ns_); }
    bool operator<(const Time& o) const { return ns_ < o.ns_; }
    bool operator>(const Time& o) const { return ns_ > o.ns_; }
    bool operator<=(const Time& o) const { return ns_ <= o.ns_; }
    bool operator>=(const Time& o) const { return ns_ >= o.ns_; }
    bool operator==(const Time& o) const { return ns_ == o.ns_; }

private:
    int64_t ns_ = 0;
};

// Optional sim-time source. If set, Clock::now() returns it instead of wall time.
// (Left unused for now: brain runs its own real-time 100Hz tick loop.)
void set_sim_time_hook(std::function<Time()> hook);

class Clock {
public:
    Clock() = default;
    explicit Clock(ClockType) {}
    Time now();
};

// ---------------------------------------------------------------------------
// QoS (mostly ignored in-process; transient_local => latched delivery)
// ---------------------------------------------------------------------------
class KeepLast {
public:
    explicit KeepLast(size_t depth) : depth_(depth) {}
    size_t depth() const { return depth_; }

private:
    size_t depth_;
};

class QoS {
public:
    QoS(size_t depth = 10) : depth_(depth) {}          // NOLINT(google-explicit-constructor) implicit from int on purpose
    QoS(KeepLast keep_last) : depth_(keep_last.depth()) {}  // NOLINT(google-explicit-constructor)
    QoS& transient_local() { transient_local_ = true; return *this; }
    QoS& reliable() { return *this; }
    QoS& best_effort() { return *this; }
    QoS& durability_volatile() { transient_local_ = false; return *this; }
    size_t depth() const { return depth_; }
    bool is_transient_local() const { return transient_local_; }

private:
    size_t depth_;
    bool transient_local_ = false;
};

class SensorDataQoS : public QoS {
public: SensorDataQoS() : QoS(5) { best_effort(); }
};

// ---------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------
using ParamValue = std::variant<bool, int64_t, double, std::string,
                                std::vector<double>, std::vector<int64_t>,
                                std::vector<std::string>, std::vector<bool>>;

class Parameter {
public:
    Parameter() = default;
    Parameter(std::string name, ParamValue value) : name_(std::move(name)), value_(std::move(value)) {}
    const std::string& get_name() const { return name_; }

    bool as_bool() const { return get<bool>(); }
    int64_t as_int() const { return get<int64_t>(); }
    double as_double() const { return get<double>(); }
    std::string as_string() const { return get<std::string>(); }
    std::vector<double> as_double_array() const { return get<std::vector<double>>(); }
    std::vector<int64_t> as_integer_array() const { return get<std::vector<int64_t>>(); }
    std::vector<std::string> as_string_array() const { return get<std::vector<std::string>>(); }

    template <typename T>
    T get_value() const {
        if constexpr (std::is_same_v<T, int>) return static_cast<int>(get<int64_t>());
        else if constexpr (std::is_same_v<T, float>) return static_cast<float>(get<double>());
        else return get<T>();
    }

    const ParamValue& value() const { return value_; }

private:
    template <typename T>
    T get() const {
        if (auto* p = std::get_if<T>(&value_)) return *p;
        // tolerate int/double cross-reads (yaml often gives int where double wanted)
        if constexpr (std::is_same_v<T, double>) {
            if (auto* p = std::get_if<int64_t>(&value_)) return double(*p);
        }
        if constexpr (std::is_same_v<T, int64_t>) {
            if (auto* p = std::get_if<double>(&value_)) return int64_t(*p);
        }
        throw std::runtime_error("parameter '" + name_ + "' type mismatch");
    }
    std::string name_;
    ParamValue value_;
};

class ParameterStore {
public:
    static ParameterStore& instance();
    void set(const std::string& name, ParamValue v);
    bool has(const std::string& name) const;
    bool get(const std::string& name, Parameter& out) const;
    // Load a ROS2-style params yaml (node -> ros__parameters -> nested) OR a plain
    // nested yaml, flattening nested keys with '.' separators.
    void load_yaml_file(const std::string& path);

private:
    mutable std::mutex mtx_;
    std::unordered_map<std::string, ParamValue> map_;
};

class ParameterCallbackHandle {
public:
    std::string name;
    std::function<void(const Parameter&)> cb;
};

class Node;  // fwd

class ParameterEventHandler {
public:
    explicit ParameterEventHandler(Node* /*node*/) {}
    std::shared_ptr<ParameterCallbackHandle> add_parameter_callback(
        const std::string& name, std::function<void(const Parameter&)> cb);
};

// ---------------------------------------------------------------------------
// Broker (internal): topic registry + executor queue
// ---------------------------------------------------------------------------
namespace detail {

using VoidPtr = std::shared_ptr<void>;
using Adapter = std::function<void(const VoidPtr&)>;

struct SubEntry {
    Adapter adapter;
};

class Broker {
public:
    static Broker& instance();

    std::shared_ptr<SubEntry> subscribe(const std::string& topic, Adapter adapter);
    void unsubscribe(const std::string& topic, const std::shared_ptr<SubEntry>& e);
    void mark_transient(const std::string& topic);
    void publish(const std::string& topic, VoidPtr msg);

    // executor
    void enqueue(std::function<void()> f);
    void spin();                 // blocks until shutdown
    void spin_some();            // drain currently-available
    void shutdown();
    bool ok() const { return ok_.load(); }

private:
    std::mutex reg_mtx_;
    std::unordered_map<std::string, std::vector<std::shared_ptr<SubEntry>>> subs_;
    std::unordered_map<std::string, VoidPtr> latched_;   // transient_local last msg
    std::unordered_map<std::string, bool> transient_;

    std::mutex q_mtx_;
    std::condition_variable q_cv_;
    std::deque<std::function<void()>> q_;
    std::atomic<bool> ok_{true};
};

// Turn a user subscription callback (any of the supported signatures) into a
// type-erased adapter over shared_ptr<void>.
template <typename T, typename CallbackT>
Adapter make_adapter(CallbackT cb) {
    return [cb = std::move(cb)](const VoidPtr& vp) mutable {
        auto sp = std::static_pointer_cast<T>(vp);
        if constexpr (std::is_invocable_v<CallbackT, const std::shared_ptr<T>&>) {
            cb(sp);
        } else if constexpr (std::is_invocable_v<CallbackT, std::shared_ptr<T>>) {
            cb(sp);
        } else if constexpr (std::is_invocable_v<CallbackT, std::shared_ptr<const T>>) {
            cb(std::static_pointer_cast<const T>(sp));
        } else if constexpr (std::is_invocable_v<CallbackT, const std::shared_ptr<const T>&>) {
            std::shared_ptr<const T> csp = sp;
            cb(csp);
        } else if constexpr (std::is_invocable_v<CallbackT, const T&>) {
            cb(*sp);
        } else if constexpr (std::is_invocable_v<CallbackT, T>) {
            cb(*sp);
        } else {
            static_assert(!std::is_same_v<T, T>, "unsupported subscription callback signature");
        }
    };
}

}  // namespace detail

// ---------------------------------------------------------------------------
// Publisher / Subscription
// ---------------------------------------------------------------------------
template <typename T>
class Publisher {
public:
    using SharedPtr = std::shared_ptr<Publisher<T>>;
    Publisher(std::string topic, const QoS& qos) : topic_(std::move(topic)) {
        if (qos.is_transient_local()) detail::Broker::instance().mark_transient(topic_);
    }
    void publish(const T& msg) {
        auto sp = std::make_shared<T>(msg);
        detail::Broker::instance().publish(topic_, std::static_pointer_cast<void>(sp));
    }
    void publish(std::unique_ptr<T> msg) {
        std::shared_ptr<T> sp(std::move(msg));
        detail::Broker::instance().publish(topic_, std::static_pointer_cast<void>(sp));
    }
    const std::string& topic() const { return topic_; }

private:
    std::string topic_;
};

template <typename T>
class Subscription {
public:
    using SharedPtr = std::shared_ptr<Subscription<T>>;
    Subscription(std::string topic, detail::Adapter adapter)
        : topic_(std::move(topic)) {
        entry_ = detail::Broker::instance().subscribe(topic_, std::move(adapter));
    }
    ~Subscription() { detail::Broker::instance().unsubscribe(topic_, entry_); }

private:
    std::string topic_;
    std::shared_ptr<detail::SubEntry> entry_;
};

// ---------------------------------------------------------------------------
// Timer
// ---------------------------------------------------------------------------
class TimerBase {
public:
    using SharedPtr = std::shared_ptr<TimerBase>;
    TimerBase() = default;
    TimerBase(std::chrono::nanoseconds period, std::function<void()> cb)
        : period_(period), cb_(std::move(cb)) {
        thread_ = std::thread([this] {
            while (running_.load()) {
                std::this_thread::sleep_for(period_);
                if (!running_.load()) break;
                if (cb_) detail::Broker::instance().enqueue(cb_);
            }
        });
    }
    ~TimerBase() { cancel(); if (thread_.joinable()) thread_.join(); }
    void cancel() { running_.store(false); }
    bool is_canceled() const { return !running_.load(); }

private:
    std::chrono::nanoseconds period_{0};
    std::function<void()> cb_;
    std::atomic<bool> running_{true};
    std::thread thread_;
};

// ---------------------------------------------------------------------------
// Logger (routes to stderr; brain mostly uses its own BrainLog)
// ---------------------------------------------------------------------------
class Logger {
public:
    explicit Logger(std::string name = "") : name_(std::move(name)) {}
    const std::string& name() const { return name_; }

private:
    std::string name_;
};

// ---------------------------------------------------------------------------
// NodeOptions / Node
// ---------------------------------------------------------------------------
class NodeOptions {
public:
    NodeOptions& arguments(const std::vector<std::string>&) { return *this; }
    NodeOptions& allow_undeclared_parameters(bool v) { allow_undeclared_ = v; return *this; }
    NodeOptions& automatically_declare_parameters_from_overrides(bool v) { auto_declare_ = v; return *this; }
    bool allow_undeclared() const { return allow_undeclared_; }

private:
    bool allow_undeclared_ = false;
    bool auto_declare_ = false;
};

// The in-process executor serializes every callback.
enum class CallbackGroupType { MutuallyExclusive };
class CallbackGroup {
public:
    using SharedPtr = std::shared_ptr<CallbackGroup>;
};
struct SubscriptionOptions {
    CallbackGroup::SharedPtr callback_group;
};

class Node : public std::enable_shared_from_this<Node> {
public:
    explicit Node(const std::string& name, const NodeOptions& = NodeOptions()) : name_(name) {
        clock_ = std::make_shared<Clock>();
    }
    virtual ~Node() = default;

    const std::string& get_name() const { return name_; }
    std::shared_ptr<Clock> get_clock() { return clock_; }
    Time now() { return clock_->now(); }
    Logger get_logger() const { return Logger(name_); }

    template <typename T>
    typename Publisher<T>::SharedPtr create_publisher(const std::string& topic, const QoS& qos) {
        return std::make_shared<Publisher<T>>(topic, qos);
    }

    CallbackGroup::SharedPtr create_callback_group(CallbackGroupType) {
        return std::make_shared<CallbackGroup>();
    }

    template <typename T, typename CallbackT>
    typename Subscription<T>::SharedPtr create_subscription(
        const std::string& topic, const QoS& qos, CallbackT&& cb, const SubscriptionOptions& = {}) {
        (void)qos;
        return std::make_shared<Subscription<T>>(
            topic, detail::make_adapter<T>(std::forward<CallbackT>(cb)));
    }

    template <typename CallbackT>
    TimerBase::SharedPtr create_wall_timer(std::chrono::nanoseconds period, CallbackT&& cb) {
        return std::make_shared<TimerBase>(period, std::function<void()>(std::forward<CallbackT>(cb)));
    }

    // ---- parameters ----
    template <typename T>
    T declare_parameter(const std::string& name, const T& default_value) {
        auto& store = ParameterStore::instance();
        if (!store.has(name)) store.set(name, to_param_value(default_value));
        return get_parameter_or(name, default_value);
    }
    // Overload accepting a parameter descriptor (validation metadata; ignored).
    template <typename T>
    T declare_parameter(const std::string& name, const T& default_value,
                        const rcl_interfaces::msg::ParameterDescriptor&) {
        return declare_parameter<T>(name, default_value);
    }

    Parameter get_parameter(const std::string& name) const {
        Parameter p;
        if (ParameterStore::instance().get(name, p)) return p;
        throw std::runtime_error("parameter not set: " + name);
    }
    bool get_parameter(const std::string& name, Parameter& out) const {
        return ParameterStore::instance().get(name, out);
    }
    // Typed two-arg form: get_parameter("name", value) -> fills value, returns found.
    template <typename T>
    bool get_parameter(const std::string& name, T& out) const {
        Parameter p;
        if (!ParameterStore::instance().get(name, p)) return false;
        out = from_param<T>(p, out);
        return true;
    }
    bool has_parameter(const std::string& name) const { return ParameterStore::instance().has(name); }

    template <typename T>
    T get_parameter_or(const std::string& name, const T& default_value) const {
        Parameter p;
        if (!ParameterStore::instance().get(name, p)) return default_value;
        return from_param<T>(p, default_value);
    }

    void set_parameter(const Parameter& p) { ParameterStore::instance().set(p.get_name(), p.value()); }

private:
    template <typename T>
    static ParamValue to_param_value(const T& v) {
        if constexpr (std::is_same_v<T, bool>) return ParamValue(bool(v));
        else if constexpr (std::is_integral_v<T>) return ParamValue(int64_t(v));
        else if constexpr (std::is_floating_point_v<T>) return ParamValue(double(v));
        else if constexpr (std::is_same_v<T, std::string>) return ParamValue(std::string(v));
        else if constexpr (std::is_same_v<T, const char*>) return ParamValue(std::string(v));
        else return ParamValue(v);
    }
    template <typename T>
    static T from_param(const Parameter& p, const T& def) {
        try {
            if constexpr (std::is_same_v<T, bool>) return p.as_bool();
            else if constexpr (std::is_integral_v<T>) return T(p.as_int());
            else if constexpr (std::is_floating_point_v<T>) return T(p.as_double());
            else if constexpr (std::is_same_v<T, std::string>) return p.as_string();
            else if constexpr (std::is_same_v<T, std::vector<double>>) return p.as_double_array();
            else if constexpr (std::is_same_v<T, std::vector<int64_t>>) return p.as_integer_array();
            else if constexpr (std::is_same_v<T, std::vector<std::string>>) return p.as_string_array();
            else return def;
        } catch (...) {
            return def;
        }
    }

    std::string name_;
    std::shared_ptr<Clock> clock_;
};

// String-literal default overload so declare/get with `"foo"` yields std::string.
template <>
inline std::string Node::declare_parameter<std::string>(const std::string& name, const std::string& def) {
    auto& store = ParameterStore::instance();
    if (!store.has(name)) store.set(name, ParamValue(def));
    return get_parameter_or<std::string>(name, def);
}

// ---------------------------------------------------------------------------
// Executors
// ---------------------------------------------------------------------------
namespace executors {
class SingleThreadedExecutor {
public:
    void add_node(std::shared_ptr<Node>) {}
    void add_node(Node*) {}
    void spin() { detail::Broker::instance().spin(); }
    void spin_some() { detail::Broker::instance().spin_some(); }
    void cancel() { detail::Broker::instance().shutdown(); }
};
}  // namespace executors

// ---------------------------------------------------------------------------
// Global init / lifecycle
// ---------------------------------------------------------------------------
void init(int argc, char** argv);
bool ok();
void shutdown();
void spin(std::shared_ptr<Node> node);

// Convenience used by original main.cpp style code.
template <typename NodeT, typename... Args>
std::shared_ptr<NodeT> make_shared_node(Args&&... args) {
    return std::make_shared<NodeT>(std::forward<Args>(args)...);
}

}  // namespace rclcpp

// ---------------------------------------------------------------------------
// Logging macros (no-op-ish; brain uses its own BrainLog). Route to stderr.
// ---------------------------------------------------------------------------
#include <cstdio>
namespace rclcpp::detail {
inline void log_line(const char* text) {std::fputs(text,stderr);std::fputc('\n',stderr);}
template<class First,class... Rest>
void log_line(const char* format,First first,Rest... rest) {std::fprintf(stderr,format,first,rest...);std::fputc('\n',stderr);}
}
#define RCLCPP_INFO(logger, ...) do { rclcpp::detail::log_line(__VA_ARGS__); } while(0)
#define RCLCPP_WARN(logger, ...) RCLCPP_INFO(logger, __VA_ARGS__)
#define RCLCPP_ERROR(logger, ...) RCLCPP_INFO(logger, __VA_ARGS__)
#define RCLCPP_DEBUG(logger, ...) do { } while (0)
#define RCLCPP_INFO_STREAM(logger, args)  do { } while (0)
#define RCLCPP_WARN_STREAM(logger, args)  do { } while (0)
#define RCLCPP_ERROR_STREAM(logger, args) do { } while (0)

// Per-call-site throttling follows the simulation clock, including reset.
#define RCLCPP_SIM_THROTTLE(log_macro, logger, clock, ms, ...) do { \
    static int64_t previous_ns = -1; \
    const int64_t current_ns = (clock).now().nanoseconds(); \
    if(previous_ns < 0 || current_ns < previous_ns || current_ns-previous_ns >= int64_t(ms)*1000000) { \
        previous_ns=current_ns; log_macro(logger, __VA_ARGS__); \
    } \
} while(0)
#define RCLCPP_INFO_THROTTLE(logger, clock, ms, ...) RCLCPP_SIM_THROTTLE(RCLCPP_INFO, logger, clock, ms, __VA_ARGS__)
#define RCLCPP_WARN_THROTTLE(logger, clock, ms, ...) RCLCPP_SIM_THROTTLE(RCLCPP_WARN, logger, clock, ms, __VA_ARGS__)
#define RCLCPP_ERROR_THROTTLE(logger, clock, ms, ...) RCLCPP_SIM_THROTTLE(RCLCPP_ERROR, logger, clock, ms, __VA_ARGS__)
