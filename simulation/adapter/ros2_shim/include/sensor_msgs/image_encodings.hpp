#pragma once

#include <stdexcept>
#include <string>

namespace sensor_msgs::image_encodings {
inline constexpr char BGR8[] = "bgr8";
inline constexpr char MONO8[] = "mono8";
inline constexpr char RGB8[] = "rgb8";
inline constexpr char MONO16[] = "mono16";
inline constexpr char BGR16[] = "bgr16";
inline constexpr char RGB16[] = "rgb16";
inline constexpr char BGRA8[] = "bgra8";
inline constexpr char RGBA8[] = "rgba8";
inline constexpr char BGRA16[] = "bgra16";
inline constexpr char RGBA16[] = "rgba16";
inline constexpr char BAYER_RGGB8[] = "bayer_rggb8";
inline constexpr char BAYER_BGGR8[] = "bayer_bggr8";
inline constexpr char BAYER_GBRG8[] = "bayer_gbrg8";
inline constexpr char BAYER_GRBG8[] = "bayer_grbg8";
inline constexpr char BAYER_RGGB16[] = "bayer_rggb16";
inline constexpr char BAYER_BGGR16[] = "bayer_bggr16";
inline constexpr char BAYER_GBRG16[] = "bayer_gbrg16";
inline constexpr char BAYER_GRBG16[] = "bayer_grbg16";
inline constexpr char YUV422[] = "yuv422";
inline constexpr char YUV422_YUY2[] = "yuv422_yuy2";

inline int bitDepth(const std::string &encoding) {
    if (!encoding.empty() && encoding.front() >= '0' && encoding.front() <= '9') {
        const auto depth = std::stoi(encoding);
        if (depth == 8 || depth == 16 || depth == 32 || depth == 64) return depth;
    } else if (!encoding.empty()) {
        if (encoding == YUV422 || encoding == YUV422_YUY2 || encoding.back() == '8') return 8;
        if (encoding.size() >= 2 && encoding.substr(encoding.size() - 2) == "16") return 16;
    }
    throw std::runtime_error("Unsupported image encoding: " + encoding);
}

inline int numChannels(const std::string &encoding) {
    if (encoding == YUV422 || encoding == YUV422_YUY2) return 2;
    if (encoding.rfind("mono", 0) == 0 || encoding.rfind("bayer_", 0) == 0) return 1;
    if (encoding.rfind("rgba", 0) == 0 || encoding.rfind("bgra", 0) == 0) return 4;
    if (encoding.rfind("rgb", 0) == 0 || encoding.rfind("bgr", 0) == 0) return 3;
    const auto separator = encoding.find('C');
    return separator == std::string::npos ? 1 : std::stoi(encoding.substr(separator + 1));
}
}
