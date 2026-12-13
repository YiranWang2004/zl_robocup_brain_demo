#pragma once
#include <stdexcept>
#include <string>

namespace ament_index_cpp {
inline std::string get_package_share_directory(const std::string &package) {
    if (package == "vision") return std::string(Z01_ASSETS_DIR) + "/src/vision";
    throw std::runtime_error("Unknown simulation package: " + package);
}
}
