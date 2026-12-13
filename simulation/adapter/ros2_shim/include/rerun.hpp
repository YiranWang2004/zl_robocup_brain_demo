#pragma once

// Simulation-only no-op facade for the Rerun C++ SDK. the Brain uses Rerun
// exclusively for diagnostics; the headless simulator deliberately keeps those
// calls type-correct without opening a recording stream or changing brain code.

#include <array>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace rerun {

namespace components {

struct Position2D {
    double x = 0.0;
    double y = 0.0;
};
using Vector2D = Position2D;

struct Position3D {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

class Vec3D {
public:
    Vec3D() = default;
    Vec3D(double x, double y, double z) : x_(x), y_(y), z_(z) {}
    float x() const { return x_; }
    float y() const { return y_; }
    float z() const { return z_; }

private:
    float x_ = 0.0F;
    float y_ = 0.0F;
    float z_ = 0.0F;
};

struct Color {
    std::uint32_t rgba = 0;

    Color() = default;
    Color(std::uint32_t value) : rgba(value) {}
    Color(std::uint8_t r, std::uint8_t g, std::uint8_t b, std::uint8_t a)
        : rgba((std::uint32_t(r) << 24) | (std::uint32_t(g) << 16) |
               (std::uint32_t(b) << 8) | std::uint32_t(a)) {}
    Color(double, double, double) {}
};

class LineStrip2D {
public:
    LineStrip2D() = default;
    LineStrip2D(std::initializer_list<Position2D>) {}
    explicit LineStrip2D(const std::vector<Position2D>&) {}

    template <typename T>
    explicit LineStrip2D(const std::vector<T>&) {}
};

}  // namespace components

using Position2D = components::Position2D;
using Vector2D = components::Vector2D;
using Vec2D = components::Position2D;
using Position3D = components::Position3D;
using Vec3D = components::Vec3D;
using Color = components::Color;
using LineStrip2D = components::LineStrip2D;

template <typename T>
using Collection = std::vector<T>;

class Chainable {
public:
    template <typename T> Chainable& with_colors(const T&) { return *this; }
    template <typename T> Chainable& with_colors(std::initializer_list<T>) { return *this; }
    template <typename T> Chainable& with_radii(const T&) { return *this; }
    template <typename T> Chainable& with_radii(std::initializer_list<T>) { return *this; }
    template <typename T> Chainable& with_labels(const T&) { return *this; }
    template <typename T> Chainable& with_labels(std::initializer_list<T>) { return *this; }
    template <typename T> Chainable& with_origins(const T&) { return *this; }
    template <typename T> Chainable& with_origins(std::initializer_list<T>) { return *this; }
    Chainable& with_origins(std::initializer_list<Position2D>) { return *this; }
    template <typename T> Chainable& with_vertex_colors(const T&) { return *this; }
    template <typename T> Chainable& with_triangle_indices(const T&) { return *this; }
    template <typename T> Chainable& with_draw_order(const T&) { return *this; }
};

class LineStrips2D : public Chainable {
public:
    LineStrips2D() = default;
    explicit LineStrips2D(const LineStrip2D&) {}
    explicit LineStrips2D(const std::vector<LineStrip2D>&) {}
    LineStrips2D(std::initializer_list<LineStrip2D>) {}
};

class Points2D : public Chainable {
public:
    Points2D() = default;
    explicit Points2D(const std::vector<Position2D>&) {}
    Points2D(std::initializer_list<Position2D>) {}
};

class Points3D : public Chainable {
public:
    Points3D() = default;
    explicit Points3D(const std::vector<Position3D>&) {}
    Points3D(std::initializer_list<Position3D>) {}
    template <typename T> explicit Points3D(const std::vector<T>&) {}
};

class Boxes2D : public Chainable {
public:
    static Boxes2D from_mins_and_sizes(
        std::initializer_list<Position2D>, std::initializer_list<Position2D>) {
        return {};
    }
    static Boxes2D from_mins_and_sizes(
        const std::vector<Position2D>&, const std::vector<Position2D>&) {
        return {};
    }
};

class Boxes3D : public Chainable {
public:
    static Boxes3D from_centers_and_half_sizes(
        std::initializer_list<Position3D>, std::initializer_list<Position3D>) {
        return {};
    }
};

class Arrows2D : public Chainable {
public:
    static Arrows2D from_vectors(std::initializer_list<Vector2D>) { return {}; }
    static Arrows2D from_vectors(const std::vector<Vector2D>&) { return {}; }
};

class Mesh3D : public Chainable {
public:
    Mesh3D() = default;
    explicit Mesh3D(const std::vector<Position3D>&) {}
};

class Scalar {
public:
    template <typename T> explicit Scalar(T) {}
};

class Text {
public:
    Text() = default;
    Text(const std::string&) {}
    Text(const char*) {}
};

enum class TextLogLevel { Info, Error };

class TextLog {
public:
    TextLog() = default;
    TextLog(const std::string&) {}
    TextLog(const char*) {}
    TextLog& with_level(TextLogLevel) { return *this; }
};

class EncodedImage {
public:
    template <typename T>
    static EncodedImage from_bytes(const T&) { return {}; }
};

enum class Clear { FLAT };

struct Error {
    bool is_err() const { return false; }
    std::string description;
};

class RecordingStream {
public:
    RecordingStream() = default;
    explicit RecordingStream(const std::string&) {}
    RecordingStream(const std::string&, const std::string&) {}

    Error connect(const std::string&) const { return {}; }
    Error save(const std::string&) const { return {}; }
    void set_time_seconds(const std::string&, double) const {}

    template <typename... Ts>
    void log(std::string_view, const Ts&...) const {}
};

}  // namespace rerun
