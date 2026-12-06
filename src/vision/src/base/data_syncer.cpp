#include "soccer_vision/base/data_syncer.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <regex>

namespace soccer_vision {

namespace {
constexpr std::int64_t kMaxPoseTimeDiffNs = 20'000'000;
constexpr auto kPoseWaitTimeout = std::chrono::milliseconds(30);
}

void DataSyncer::LoadData(const std::string &data_dir) {
    if (!std::filesystem::is_directory(data_dir)) {
        throw std::runtime_error("data directory does not exist: " + data_dir);
    }
    data_dir_ = data_dir;
    // list all files in the directory
    std::vector<std::string> files;
    for (const auto &entry : std::filesystem::directory_iterator(data_dir)) {
        files.push_back(entry.path().filename());
    }
    // regex for matching file names color_xx.xx.jpg, parse xx.xx as timestamp
    std::regex color_file_regex("color_([0-9]+\\.[0-9]+)\\.jpg");
    std::smatch m;
    for (const std::string &file : files) {
        if (std::regex_match(file, m, color_file_regex)) {
            double timestamp = std::stod(m[1].str());
            // std::cout << std::fixed << timestamp << std::endl;
            std::cout << "found timestamp : " << std::fixed << timestamp << std::endl;
            time_stamp_list_.push_back(timestamp);
        }
    }
    std::sort(time_stamp_list_.begin(), time_stamp_list_.end());
    data_index_ = 0;
    std::cout << "loaded " << time_stamp_list_.size() << " data" << std::endl;
}

void DataSyncer::AddDepth(const DepthDataBlock &depth_data) {
    if (!enable_depth_) return;
    std::lock_guard<std::mutex> lock(depth_buffer_mutex_);
    depth_buffer_.push_back(depth_data);
}

void DataSyncer::AddPose(const PoseDataBlock &pose_data) {
    {
        std::lock_guard<std::mutex> lock(pose_buffer_mutex_);
        pose_buffer_.push_back(pose_data);
    }
    if (pose_data.timestamp_ns > 0) {
        pose_buffer_updated_.notify_all();
    }
}

SyncedDataBlock DataSyncer::getSyncedDataBlock() {
    std::string color_file_path = data_dir_ + "/color_" + std::to_string(time_stamp_list_[data_index_]) + ".jpg";
    std::string depth_file_path = data_dir_ + "/depth_" + std::to_string(time_stamp_list_[data_index_]) + ".png";
    std::string pose_file_path = data_dir_ + "/pose_" + std::to_string(time_stamp_list_[data_index_]) + ".yaml";
    double timestamp = time_stamp_list_[data_index_];
    SyncedDataBlock synced_data;

    if (std::filesystem::exists(color_file_path)) {
        ColorDataBlock color_data;
        color_data.data = cv::imread(color_file_path);
        color_data.timestamp = timestamp;
        synced_data.color_data = color_data;
    } else {
        std::cout << "color file not found: " << color_file_path << std::endl;
    }

    if (enable_depth_) {
        if (std::filesystem::exists(depth_file_path)) {
            DepthDataBlock depth_data;
            depth_data.data = cv::imread(depth_file_path, cv::IMREAD_ANYDEPTH);
            depth_data.timestamp = timestamp;
            synced_data.depth_data = depth_data;
        } else {
            std::cout << "depth file not found: " << depth_file_path << std::endl;
        }
    }

    if (std::filesystem::exists(pose_file_path)) {
        PoseDataBlock pose_data;
        YAML::Node pose_node = YAML::LoadFile(pose_file_path);
        if (pose_node["pose"]) {
            pose_data.data = pose_node["pose"].as<Pose>();
        } else {
            pose_data.data = pose_node.as<Pose>();
        }
        pose_data.timestamp = timestamp;
        synced_data.pose_data = pose_data;
    } else {
        std::cout << "pose file not found: " << pose_file_path << std::endl;
    }

    data_index_ = (data_index_ + 1) % time_stamp_list_.size();
    if (data_index_ == 0) {
        std::cout << "looped all data, reset index to 0" << std::endl;
    }
    return synced_data;
}

bool DataSyncer::MatchStampedPose(std::int64_t color_timestamp_ns, PoseDataBlock &matched_pose, PoseSyncInfo &info) {
    std::unique_lock<std::mutex> lock(pose_buffer_mutex_);
    const PoseDataBlock *closest_pose = nullptr;
    auto smallest_diff = std::numeric_limits<std::int64_t>::max();
    // Source-stamped poses can arrive out of order, so check the whole cache.
    for (auto it = pose_buffer_.crbegin(); it != pose_buffer_.crend(); ++it) {
        if (it->timestamp_ns <= 0) continue;
        const auto diff = std::abs(it->timestamp_ns - color_timestamp_ns);
        if (diff < smallest_diff) {
            smallest_diff = diff;
            closest_pose = &*it;
            if (diff == 0) break;
        }
    }
    if (!closest_pose) return false;

    const auto pose_offset = closest_pose->timestamp_ns - color_timestamp_ns;
    info.offset_ms = pose_offset / 1e6;
    if (pose_offset > kMaxPoseTimeDiffNs) {
        info.status = PoseSyncInfo::Status::TooNew;
        return false;
    }
    if (pose_offset >= -kMaxPoseTimeDiffNs) {
        matched_pose = *closest_pose;
        info.status = PoseSyncInfo::Status::Matched;
        return true;
    }

    const auto wait_start = std::chrono::steady_clock::now();
    const auto deadline = wait_start + kPoseWaitTimeout;
    while (pose_buffer_updated_.wait_until(lock, deadline) == std::cv_status::no_timeout &&
           std::chrono::steady_clock::now() < deadline) {
        // A burst can add several poses before the RGB callback wakes. Use the newest
        // in-window pose so an eligible update is not lost if another pose follows it.
        const auto newest_match = std::find_if(pose_buffer_.crbegin(), pose_buffer_.crend(),
                                               [color_timestamp_ns](const PoseDataBlock &pose) {
            return pose.timestamp_ns > 0 &&
                   std::abs(pose.timestamp_ns - color_timestamp_ns) < kMaxPoseTimeDiffNs;
        });
        if (newest_match != pose_buffer_.crend()) {
            matched_pose = *newest_match;
            info.offset_ms = (matched_pose.timestamp_ns - color_timestamp_ns) / 1e6;
            info.wait_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - wait_start).count();
            info.status = PoseSyncInfo::Status::Matched;
            return true;
        }
    }
    info.wait_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - wait_start).count();
    info.status = PoseSyncInfo::Status::TimedOut;
    return false;
}

SyncedDataBlock DataSyncer::getSyncedDataBlock(const ColorDataBlock &color_data) {
    SyncedDataBlock synced_data;
    synced_data.color_data = color_data;

    const bool use_source_stamps = color_data.timestamp_ns > 0;
    if (use_source_stamps && !MatchStampedPose(color_data.timestamp_ns, synced_data.pose_data, synced_data.pose_sync)) {
        return synced_data;
    }

    const double color_timestamp = color_data.timestamp;
    if (enable_depth_) {
        DepthBuffer depth_buffer_cp;
        {
            std::lock_guard<std::mutex> lock(depth_buffer_mutex_);
            depth_buffer_cp = depth_buffer_;
        }
        double smallest_depth_timestamp_diff = DBL_MAX;
        for (DepthBuffer::reverse_iterator it = depth_buffer_cp.rbegin(); it != depth_buffer_cp.rbegin() + kDepthBufferLength; ++it) {
            double diff = std::abs(it->timestamp - color_timestamp);
            if (diff < smallest_depth_timestamp_diff) {
                smallest_depth_timestamp_diff = diff;
                synced_data.depth_data = *it;
                synced_data.depth_data.timestamp = it->timestamp;
                it->data.copyTo(synced_data.depth_data.data);
            } else {
                break;
            }
        }
    }

    if (use_source_stamps) return synced_data;

    PoseBuffer pose_buffer_cp;
    {
        std::lock_guard<std::mutex> lock(pose_buffer_mutex_);
        pose_buffer_cp = pose_buffer_;
    }

    double smallest_pose_timestamp_diff = DBL_MAX;
    for (PoseBuffer::reverse_iterator it = pose_buffer_cp.rbegin(); it != pose_buffer_cp.rbegin() + kPoseBufferLength; ++it) {
        double diff = std::abs(it->timestamp - color_timestamp);
        if (diff < smallest_pose_timestamp_diff) {
            smallest_pose_timestamp_diff = diff;
            synced_data.pose_data = *it;
        } else {
            break;
        }
    }
    if (synced_data.pose_data.timestamp > 0.0) {
        synced_data.pose_sync.status = PoseSyncInfo::Status::Matched;
        synced_data.pose_sync.offset_ms = (synced_data.pose_data.timestamp - color_timestamp) * 1000.0;
    }
    return synced_data;
}

} // namespace soccer_vision
