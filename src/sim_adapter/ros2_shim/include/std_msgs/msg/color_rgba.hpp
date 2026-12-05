#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace std_msgs {
namespace msg {

struct ColorRGBA {
    float r = 0;
    float g = 0;
    float b = 0;
    float a = 0;
    using SharedPtr = std::shared_ptr<ColorRGBA>;
    using ConstSharedPtr = std::shared_ptr<const ColorRGBA>;
};

}  // namespace msg
}  // namespace std_msgs
