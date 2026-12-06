#include "sim/rgbd_frame.h"

#include <charconv>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace sim {
namespace {
uint64_t little_endian(std::string_view bytes, size_t offset, size_t size)
{
    uint64_t value = 0;
    for (size_t i = 0; i < size; ++i)
        value |= uint64_t(static_cast<unsigned char>(bytes[offset + i])) << (i * 8);
    return value;
}

template <class T, class Bits> T real(std::string_view bytes, size_t offset)
{
    const Bits bits = little_endian(bytes, offset, sizeof(T));
    T result;
    std::memcpy(&result, &bits, sizeof(T));
    return result;
}
}

uint32_t rgbd_frame_number(const SExpr &announcement)
{
    const auto *name = announcement.find("n");
    const auto *number = announcement.find("f");
    if (!name || name->str(1) != "rgbd" || !number)
        throw std::runtime_error("Unexpected RGB-D announcement");
    const auto text = number->str(1);
    uint32_t frame = 0;
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), frame);
    if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size())
        throw std::runtime_error("Invalid RGB-D frame number");
    return frame;
}

RgbdFrame decode_rgbd(std::string_view bytes, uint32_t announced_frame)
{
    constexpr size_t fixed_header_size = 56;
    if (bytes.size() < fixed_header_size || bytes.substr(0, 4) != "RGBD" ||
        bytes[4] != 1 || bytes[5] != 3)
        throw std::runtime_error("Expected RGB-D v1 with RGB and depth");
    const size_t header = little_endian(bytes, 6, 2);
    const size_t name_length = little_endian(bytes, 52, 4);
    const int width = little_endian(bytes, 20, 2);
    const int height = little_endian(bytes, 22, 2);
    const size_t pixels = size_t(width) * height;
    const size_t colors = little_endian(bytes, 44, 4);
    const size_t depths = little_endian(bytes, 48, 4);
    if (header != fixed_header_size + name_length || header > bytes.size() ||
        bytes.substr(fixed_header_size, name_length) != "rgbd" ||
        little_endian(bytes, 16, 4) != announced_frame ||
        !pixels || colors != pixels * 3 || depths != pixels * 2 ||
        colors + depths != bytes.size() - header)
        throw std::runtime_error("RGB-D frame header does not match its announcement or payload");
    const double time = real<double, uint64_t>(bytes, 8);
    const double scale = real<float, uint32_t>(bytes, 40);
    const std::array<double, 4> k{real<float, uint32_t>(bytes, 24), real<float, uint32_t>(bytes, 28),
                                  real<float, uint32_t>(bytes, 32), real<float, uint32_t>(bytes, 36)};
    if (!std::isfinite(time) || time < 0 || !std::isfinite(scale) || scale <= 0 ||
        !std::isfinite(k[0]) || k[0] <= 0 || !std::isfinite(k[1]) || k[1] <= 0 ||
        !std::isfinite(k[2]) || !std::isfinite(k[3]))
        throw std::runtime_error("Invalid RGB-D timestamp, depth scale or intrinsics");
    return {width, height, k, time, scale, bytes.substr(header, colors),
            bytes.substr(header + colors, depths)};
}

} // namespace sim
