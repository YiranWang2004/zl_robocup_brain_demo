#pragma once
// Minimal sensor_msgs PointCloud2 modifier/iterator (no ROS2). Just enough for
// brain's visualization point-cloud publisher to compile and run safely (the
// cloud has no consumer in the sim client).
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "sensor_msgs/msg/point_cloud2.hpp"

namespace sensor_msgs {

class PointCloud2Modifier {
public:
    explicit PointCloud2Modifier(sensor_msgs::msg::PointCloud2& cloud) : cloud_(cloud) {}

    // setPointCloud2Fields(n, name, count, datatype, ...) -- variadic triples.
    template <typename... Args>
    void setPointCloud2Fields(int n_fields, Args... args) {
        cloud_.fields.clear();
        uint32_t offset = 0;
        add_fields(offset, args...);
        (void)n_fields;
        cloud_.point_step = offset;
        cloud_.row_step = cloud_.point_step * cloud_.width;
    }

    void resize(size_t n) {
        cloud_.width = static_cast<uint32_t>(n);
        cloud_.row_step = cloud_.point_step * cloud_.width;
        cloud_.data.resize(static_cast<size_t>(cloud_.row_step) * cloud_.height);
    }

private:
    void add_fields(uint32_t&) {}
    template <typename... Rest>
    void add_fields(uint32_t& offset, const char* name, int count, uint8_t datatype, Rest... rest) {
        sensor_msgs::msg::PointField f;
        f.name = name;
        f.offset = offset;
        f.datatype = datatype;
        f.count = static_cast<uint32_t>(count);
        cloud_.fields.push_back(f);
        offset += 4 * static_cast<uint32_t>(count);  // FLOAT32/INT32 assumed (4 bytes)
        add_fields(offset, rest...);
    }
    sensor_msgs::msg::PointCloud2& cloud_;
};

template <typename T>
class PointCloud2Iterator {
public:
    PointCloud2Iterator(sensor_msgs::msg::PointCloud2& cloud, const std::string& field_name)
        : data_(cloud.data.data()), point_step_(cloud.point_step) {
        for (const auto& f : cloud.fields) {
            if (f.name == field_name) { offset_ = f.offset; break; }
        }
    }
    T& operator*() { return *reinterpret_cast<T*>(data_ + offset_); }
    PointCloud2Iterator& operator++() { data_ += point_step_; return *this; }

private:
    uint8_t* data_ = nullptr;
    uint32_t point_step_ = 0;
    uint32_t offset_ = 0;
};

}  // namespace sensor_msgs
