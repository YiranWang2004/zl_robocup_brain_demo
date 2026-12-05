#pragma once
// Minimal rcl_interfaces::msg::ParameterDescriptor stub. brain fills these for
// param validation ranges; in-process we accept and ignore them.
#include <cstdint>
#include <string>
#include <vector>

namespace rcl_interfaces {
namespace msg {

struct ParameterType {
    static constexpr uint8_t PARAMETER_NOT_SET = 0;
    static constexpr uint8_t PARAMETER_BOOL = 1;
    static constexpr uint8_t PARAMETER_INTEGER = 2;
    static constexpr uint8_t PARAMETER_DOUBLE = 3;
    static constexpr uint8_t PARAMETER_STRING = 4;
    static constexpr uint8_t PARAMETER_BYTE_ARRAY = 5;
    static constexpr uint8_t PARAMETER_BOOL_ARRAY = 6;
    static constexpr uint8_t PARAMETER_INTEGER_ARRAY = 7;
    static constexpr uint8_t PARAMETER_DOUBLE_ARRAY = 8;
    static constexpr uint8_t PARAMETER_STRING_ARRAY = 9;
};

struct IntegerRange {
    int64_t from_value = 0;
    int64_t to_value = 0;
    uint64_t step = 0;
};

struct FloatingPointRange {
    double from_value = 0;
    double to_value = 0;
    double step = 0;
};

struct ParameterDescriptor {
    std::string name;
    uint8_t type = 0;
    std::string description;
    std::string additional_constraints;
    bool read_only = false;
    bool dynamic_typing = false;
    std::vector<FloatingPointRange> floating_point_range;
    std::vector<IntegerRange> integer_range;
};

}  // namespace msg
}  // namespace rcl_interfaces
