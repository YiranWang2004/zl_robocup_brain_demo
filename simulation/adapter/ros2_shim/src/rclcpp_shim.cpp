// Implementation of the in-process rclcpp shim (see include/rclcpp/rclcpp.hpp).
#include "rclcpp/rclcpp.hpp"

#include <algorithm>

#include <yaml-cpp/yaml.h>

namespace rclcpp {

// ---------------------------------------------------------------------------
// Clock / sim-time hook
// ---------------------------------------------------------------------------
namespace {
std::mutex g_time_mtx;
std::function<Time()> g_sim_time_hook;
}  // namespace

void set_sim_time_hook(std::function<Time()> hook) {
    std::lock_guard<std::mutex> lk(g_time_mtx);
    g_sim_time_hook = std::move(hook);
}

Time Clock::now() {
    {
        std::lock_guard<std::mutex> lk(g_time_mtx);
        if (g_sim_time_hook) return g_sim_time_hook();
    }
    auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                  std::chrono::system_clock::now().time_since_epoch())
                  .count();
    return Time(static_cast<int64_t>(ns));
}

// ---------------------------------------------------------------------------
// ParameterStore
// ---------------------------------------------------------------------------
ParameterStore& ParameterStore::instance() {
    static ParameterStore s;
    return s;
}

void ParameterStore::set(const std::string& name, ParamValue v) {
    std::lock_guard<std::mutex> lk(mtx_);
    map_[name] = std::move(v);
}

bool ParameterStore::has(const std::string& name) const {
    std::lock_guard<std::mutex> lk(mtx_);
    return map_.find(name) != map_.end();
}

bool ParameterStore::get(const std::string& name, Parameter& out) const {
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = map_.find(name);
    if (it == map_.end()) return false;
    out = Parameter(name, it->second);
    return true;
}

namespace {
// Convert a scalar YAML node to a ParamValue, guessing the type.
ParamValue scalar_to_param(const YAML::Node& n) {
    // Try bool, then int, then double, else string.
    const std::string s = n.Scalar();
    if (s == "true" || s == "false" || s == "True" || s == "False") {
        return ParamValue(s == "true" || s == "True");
    }
    try {
        std::size_t pos = 0;
        long long iv = std::stoll(s, &pos);
        if (pos == s.size()) return ParamValue(static_cast<int64_t>(iv));
    } catch (...) {
    }
    try {
        std::size_t pos = 0;
        double dv = std::stod(s, &pos);
        if (pos == s.size()) return ParamValue(dv);
    } catch (...) {
    }
    return ParamValue(s);
}

void flatten(const YAML::Node& node, const std::string& prefix, ParameterStore& store) {
    if (node.IsMap()) {
        for (auto it = node.begin(); it != node.end(); ++it) {
            const std::string key = it->first.as<std::string>();
            // ROS2 params files wrap real params under "<node_name>: ros__parameters:".
            // Both the node-name level and the "ros__parameters" level are
            // transparent so that "robot.robot_height" (not
            // "brain_node.robot.robot_height") is what brain reads.
            const YAML::Node& child = it->second;
            const bool is_ros_params_key = (key == "ros__parameters" || key == "/**");
            const bool is_node_wrapper =
                child.IsMap() && child["ros__parameters"];  // this key is a node name
            std::string child_prefix;
            if (is_ros_params_key || is_node_wrapper) {
                child_prefix = prefix;  // transparent wrapper level
            } else {
                child_prefix = prefix.empty() ? key : prefix + "." + key;
            }
            flatten(child, child_prefix, store);
        }
    } else if (node.IsSequence()) {
        // Homogeneous scalar sequence -> typed array; else store per-index (rare).
        bool all_double = true, all_int = true, all_string = true, all_bool = true;
        std::vector<double> dv;
        std::vector<int64_t> iv;
        std::vector<std::string> sv;
        std::vector<bool> bv;
        for (const auto& e : node) {
            if (!e.IsScalar()) { all_double = all_int = all_string = all_bool = false; break; }
            ParamValue pv = scalar_to_param(e);
            if (auto* p = std::get_if<double>(&pv)) dv.push_back(*p); else all_double = false;
            if (auto* p = std::get_if<int64_t>(&pv)) { iv.push_back(*p); dv.push_back(double(*p)); } else all_int = false;
            if (auto* p = std::get_if<std::string>(&pv)) sv.push_back(*p); else all_string = false;
            if (auto* p = std::get_if<bool>(&pv)) bv.push_back(*p); else all_bool = false;
        }
        if (all_bool && !bv.empty()) store.set(prefix, ParamValue(bv));
        else if (all_int && !iv.empty()) store.set(prefix, ParamValue(iv));
        else if ((all_double || all_int) && !dv.empty()) store.set(prefix, ParamValue(dv));
        else if (all_string && !sv.empty()) store.set(prefix, ParamValue(sv));
    } else if (node.IsScalar()) {
        store.set(prefix, scalar_to_param(node));
    }
}
}  // namespace

void ParameterStore::load_yaml_file(const std::string& path) {
    YAML::Node root = YAML::LoadFile(path);
    flatten(root, "", *this);
}

// ---------------------------------------------------------------------------
// ParameterEventHandler
// ---------------------------------------------------------------------------
std::shared_ptr<ParameterCallbackHandle> ParameterEventHandler::add_parameter_callback(
    const std::string& name, std::function<void(const Parameter&)> cb) {
    auto h = std::make_shared<ParameterCallbackHandle>();
    h->name = name;
    h->cb = std::move(cb);
    // NOTE: no external param updates yet; handle is stored by caller. When a
    // runtime param-set channel is added, invoke these on change.
    return h;
}

// ---------------------------------------------------------------------------
// Broker
// ---------------------------------------------------------------------------
namespace detail {

Broker& Broker::instance() {
    static Broker b;
    return b;
}

std::shared_ptr<SubEntry> Broker::subscribe(const std::string& topic, Adapter adapter) {
    auto e = std::make_shared<SubEntry>();
    e->adapter = std::move(adapter);
    VoidPtr latched;
    {
        std::lock_guard<std::mutex> lk(reg_mtx_);
        subs_[topic].push_back(e);
        auto it = latched_.find(topic);
        if (it != latched_.end()) latched = it->second;
    }
    // Deliver latched (transient_local) message to the late subscriber.
    if (latched) {
        Adapter a = e->adapter;
        enqueue([a, latched]() { a(latched); });
    }
    return e;
}

void Broker::unsubscribe(const std::string& topic, const std::shared_ptr<SubEntry>& e) {
    std::lock_guard<std::mutex> lk(reg_mtx_);
    auto it = subs_.find(topic);
    if (it == subs_.end()) return;
    auto& v = it->second;
    v.erase(std::remove(v.begin(), v.end(), e), v.end());
}

void Broker::mark_transient(const std::string& topic) {
    std::lock_guard<std::mutex> lk(reg_mtx_);
    transient_[topic] = true;
}

void Broker::publish(const std::string& topic, VoidPtr msg) {
    std::vector<std::shared_ptr<SubEntry>> targets;
    {
        std::lock_guard<std::mutex> lk(reg_mtx_);
        auto it = subs_.find(topic);
        if (it != subs_.end()) targets = it->second;
        if (transient_.count(topic)) latched_[topic] = msg;
    }
    for (auto& e : targets) {
        Adapter a = e->adapter;
        enqueue([a, msg]() { a(msg); });
    }
}

void Broker::enqueue(std::function<void()> f) {
    {
        std::lock_guard<std::mutex> lk(q_mtx_);
        q_.push_back(std::move(f));
    }
    q_cv_.notify_one();
}

void Broker::spin() {
    while (ok_.load()) {
        std::function<void()> f;
        {
            std::unique_lock<std::mutex> lk(q_mtx_);
            q_cv_.wait(lk, [this] { return !q_.empty() || !ok_.load(); });
            if (!ok_.load() && q_.empty()) break;
            f = std::move(q_.front());
            q_.pop_front();
        }
        if (f) f();
    }
}

void Broker::spin_some() {
    for (;;) {
        std::function<void()> f;
        {
            std::lock_guard<std::mutex> lk(q_mtx_);
            if (q_.empty()) break;
            f = std::move(q_.front());
            q_.pop_front();
        }
        if (f) f();
    }
}

void Broker::shutdown() {
    ok_.store(false);
    q_cv_.notify_all();
}

}  // namespace detail

// ---------------------------------------------------------------------------
// Global lifecycle
// ---------------------------------------------------------------------------
void init(int /*argc*/, char** /*argv*/) { /* nothing to init in-process */ }
bool ok() { return detail::Broker::instance().ok(); }
void shutdown() { detail::Broker::instance().shutdown(); }
void spin(std::shared_ptr<Node>) { detail::Broker::instance().spin(); }

}  // namespace rclcpp
