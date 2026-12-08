#include "soccer_vision/vision_node.h"

#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <sstream>
#include <fstream>

#include <yaml-cpp/yaml.h>
#include <sensor_msgs/image_encodings.hpp>
#include "ament_index_cpp/get_package_share_directory.hpp"

#include "vision_interface/msg/detected_object.hpp"
#include "vision_interface/msg/detections.hpp"

#include "soccer_vision/base/data_syncer.hpp"
#include "soccer_vision/base/data_logger.hpp"
#include "soccer_vision/base/vision_run_log.h"
#include "soccer_vision/base/misc_utils.hpp"
#include "soccer_vision/model//detector.h"
#include "soccer_vision/model//segmentor.h"
#include "soccer_vision/pose_estimator/pose_estimator.h"
#include "soccer_vision/img_bridge.h"

namespace soccer_vision {

namespace {

using RunLogLevel = VisionRunLog::Level;

constexpr std::int64_t kImageStreamTimeoutMs = 1000;
constexpr int kMissingImageWarningInterval = 10;

void LogMissingImageWarning(VisionRunLog &log, std::uint64_t frame, const char *stream, int &missing_frames) {
    if (++missing_frames == kMissingImageWarningInterval) {
        missing_frames = 0;
        log.Write(RunLogLevel::Warning, "帧=" + std::to_string(frame) + " " + stream
                  + "=连续" + std::to_string(kMissingImageWarningInterval) + "帧缺失或不可用");
    }
}

std::int64_t SteadyTimeMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string FramePrefix(std::uint64_t frame, const builtin_interfaces::msg::Time *stamp, const char *rgb_status) {
    std::ostringstream line;
    line << "帧=" << frame << " RGB时间戳=";
    if (stamp && (stamp->sec != 0 || stamp->nanosec != 0)) {
        line << stamp->sec << '.' << std::setfill('0') << std::setw(9) << stamp->nanosec;
    } else {
        line << "N/A";
    }
    line << " RGB=" << rgb_status;
    return line.str();
}

void WritePoseInfo(std::ostream &line, const PoseSyncInfo &info) {
    line << std::fixed << std::setprecision(1) << " 位姿时差=";
    if (info.offset_ms) line << *info.offset_ms << "ms";
    else line << "N/A";
    line << " 等待=" << info.wait_ms << "ms";
    switch (info.status) {
        case PoseSyncInfo::Status::Matched: line << " 位姿=已配对"; break;
        case PoseSyncInfo::Status::TooNew: line << " 位姿=过新"; break;
        case PoseSyncInfo::Status::TimedOut: line << " 位姿=等待超时"; break;
        case PoseSyncInfo::Status::Missing: line << " 位姿=未配对"; break;
    }
}

constexpr float kDefaultBallConfidence = 0.7F;
constexpr float kDistantBallConfidence = 0.5F;
constexpr double kBallConfidenceDistance = 6.0;
constexpr double kBallSizeCheckDistance = 8.0;
constexpr double kMinBallAspectRatio = 0.7;
constexpr double kMaxBallAspectRatio = 1.45;
constexpr int kBallAspectRatioEdgeMarginPx = 10;
constexpr double kPercentScale = 100.0;
constexpr double kUpperBodyHeightPercent = 60.0;
constexpr double kMaxBallUpperBodyOverlap = 0.75;

bool RejectBallBox(const cv::Rect &bbox, const cv::Size &image_size,
                   const std::vector<cv::Rect2d> &scaled_upper_body_boxes) {
    if (bbox.empty()) return true;

    const bool near_image_edge = bbox.x <= kBallAspectRatioEdgeMarginPx ||
        bbox.y <= kBallAspectRatioEdgeMarginPx ||
        bbox.x + bbox.width >= image_size.width - 1 - kBallAspectRatioEdgeMarginPx ||
        bbox.y + bbox.height >= image_size.height - 1 - kBallAspectRatioEdgeMarginPx;
    if (!near_image_edge) {
        const double aspect_ratio = static_cast<double>(bbox.width) / bbox.height;
        if (aspect_ratio < kMinBallAspectRatio || aspect_ratio > kMaxBallAspectRatio) return true;
    }

    // Both rectangles use hundredths of a pixel on Y to keep the 60% cut exact.
    const cv::Rect2d ball_box(bbox.x, bbox.y * kPercentScale, bbox.width, bbox.height * kPercentScale);
    const double max_overlap_area = ball_box.area() * kMaxBallUpperBodyOverlap;
    return std::any_of(scaled_upper_body_boxes.begin(), scaled_upper_body_boxes.end(),
                       [&](const cv::Rect2d &upper_body_box) {
                           return (ball_box & upper_body_box).area() > max_overlap_area;
                       });
}

bool RejectBallProjection(const DetectionRes &detection, const Pose &eye_to_foot,
                          const Pose &projected_ball_foot, const Intrinsics &intr,
                          float expected_radius, float radius_tolerance, bool check_size) {
    const auto xyz_foot = projected_ball_foot.getTranslationVec();
    const cv::Point3f point_camera = eye_to_foot.inverse() *
        cv::Point3f(xyz_foot[0], xyz_foot[1], xyz_foot[2]);
    const float z = point_camera.z;
    if (!std::isfinite(z) || z <= 0.0F || !std::isfinite(intr.fx) || intr.fx <= 0.0F ||
        !std::isfinite(intr.fy) || intr.fy <= 0.0F ||
        detection.bbox.width <= 0 || detection.bbox.height <= 0) {
        return true;
    }
    if (!check_size) return false;

    // Use the longer observed side for both edge and occluded detections.
    const float estimated_radius = 0.5F * z * std::max(
        detection.bbox.width / intr.fx, detection.bbox.height / intr.fy);
    return !std::isfinite(estimated_radius) ||
           std::abs(estimated_radius - expected_radius) > radius_tolerance;
}

void AdjustEdgeBallCenter(const DetectionRes &detection, const cv::Size &image_size,
                          const Intrinsics &intr, float radius, float radius_tolerance,
                          cv::Point3f &center_camera) {
    const cv::Rect bbox = detection.bbox & cv::Rect(0, 0, image_size.width, image_size.height);
    if (bbox.empty() || !std::isfinite(center_camera.x) || !std::isfinite(center_camera.y) ||
        !std::isfinite(center_camera.z) || center_camera.z <= 0.0F ||
        !std::isfinite(intr.fx) || intr.fx <= 0.0F ||
        !std::isfinite(intr.fy) || intr.fy <= 0.0F) return;

    const bool left = bbox.x <= 0;
    const bool right = bbox.x + bbox.width >= image_size.width - 1;
    const bool top = bbox.y <= 0;
    const bool bottom = bbox.y + bbox.height >= image_size.height - 1;
    const bool horizontal_edge = left != right;
    const bool vertical_edge = top != bottom;
    if (!horizontal_edge && !vertical_edge) return;

    const float visible_width = bbox.width * center_camera.z / intr.fx;
    const float visible_height = bbox.height * center_camera.z / intr.fy;
    // The unclipped (long) side must still resemble a full ball diameter.
    const bool horizontal_short_side = visible_width <= visible_height;
    if ((horizontal_short_side && !horizontal_edge) ||
        (!horizontal_short_side && !vertical_edge) ||
        std::abs(0.5F * std::max(visible_width, visible_height) - radius) > radius_tolerance) return;

    const cv::Point2f center_uv = intr.Project(center_camera);
    if (!std::isfinite(center_uv.x) || !std::isfinite(center_uv.y)) return;

    if (horizontal_short_side) {
        const float inner_u = left ? static_cast<float>(bbox.x + bbox.width)
                                   : static_cast<float>(bbox.x);
        const float inner_x = intr.BackProject(cv::Point2f(inner_u, center_uv.y), center_camera.z).x;
        if (!std::isfinite(inner_x)) return;
        const float distance = left ? inner_x - center_camera.x : center_camera.x - inner_x;
        if (distance < radius) center_camera.x = left ? inner_x - radius : inner_x + radius;
    } else {
        const float inner_v = top ? static_cast<float>(bbox.y + bbox.height)
                                  : static_cast<float>(bbox.y);
        const float inner_y = intr.BackProject(cv::Point2f(center_uv.x, inner_v), center_camera.z).y;
        if (!std::isfinite(inner_y)) return;
        const float distance = top ? inner_y - center_camera.y : center_camera.y - inner_y;
        if (distance < radius) center_camera.y = top ? inner_y - radius : inner_y + radius;
    }
}

bool EstimateDepthAtPixel(const cv::Mat &depth, const cv::Point2f &uv, const Intrinsics &intr,
                          cv::Point3f &position_camera) {
    if (depth.empty() || depth.type() != CV_32FC1 ||
        !std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
    if (uv.x < 0 || uv.y < 0 || uv.x > depth.cols || uv.y > depth.rows) return false;

    const int u = std::clamp(cvRound(uv.x), 0, depth.cols - 1);
    const int v = std::clamp(cvRound(uv.y), 0, depth.rows - 1);
    const cv::Rect sample = cv::Rect(u - 2, v - 2, 5, 5) &
                            cv::Rect(0, 0, depth.cols, depth.rows);
    std::vector<float> depths;
    for (int y = sample.y; y < sample.y + sample.height; ++y) {
        for (int x = sample.x; x < sample.x + sample.width; ++x) {
            const float value = depth.at<float>(y, x);
            if (std::isfinite(value) && value > 0.05F && value < 20.0F) depths.push_back(value);
        }
    }
    if (depths.empty()) return false;
    auto middle = depths.begin() + depths.size() / 2;
    std::nth_element(depths.begin(), middle, depths.end());
    position_camera = intr.BackProject(uv, *middle);
    return true;
}

} // namespace

VisionNode::VisionNode(const std::string &node_name, VisionRunLog &run_log, const rclcpp::NodeOptions &options) :
    rclcpp::Node(node_name, options), run_log_(run_log) {
    this->declare_parameter<bool>("offline_mode", false);
    this->declare_parameter<bool>("show_det", false);
    this->declare_parameter<bool>("show_seg", false);
    this->declare_parameter<bool>("publish_det_img", false);
    this->declare_parameter<int>("publish_det_img_fps", 15);
    this->declare_parameter<int>("publish_det_img_quality", 70);
    this->declare_parameter<double>("publish_det_img_scale", 1.0);
    this->declare_parameter<bool>("save_data", true);
    this->declare_parameter<bool>("save_depth", true);
    this->declare_parameter<int>("save_fps", 3);
    this->declare_parameter<std::string>("robot_name", "");
    this->declare_parameter<std::string>("detection_model_path", "");
    this->declare_parameter<std::string>("segmentation_model_path", "");
    this->declare_parameter<std::string>("color_topic", "");
    this->declare_parameter<std::string>("depth_topic", "");
    this->declare_parameter<std::string>("intrin_topic", "");
}

// TODO(GW): oneline offline
void VisionNode::Init(const std::string &cfg_template_path, const std::string &cfg_path) {
    if (!std::filesystem::exists(cfg_template_path)) {
        throw std::runtime_error("配置文件不存在 " + cfg_template_path);
    }

    YAML::Node node = YAML::LoadFile(cfg_template_path);
    if (!std::filesystem::exists(cfg_path)) {
        std::cout << "Warning: Configuration file empty!" << std::endl;
    } else {
        YAML::Node cfg_node = YAML::LoadFile(cfg_path);
        // merge input cfg to template cfg
        MergeYAML(node, cfg_node);
    }

    std::cout << "loaded file: " << std::endl
              << node << std::endl;

    // Store config node for later use (e.g., when updating intrinsics)
    config_node_ = node;

    this->get_parameter<bool>("show_det", show_det_);
    this->get_parameter<bool>("show_seg", show_seg_);
    this->get_parameter<bool>("publish_det_img", publish_det_img_);
    this->get_parameter<int>("publish_det_img_fps", publish_det_img_fps_);
    this->get_parameter<int>("publish_det_img_quality", publish_det_img_quality_);
    publish_det_img_quality_ = std::clamp(publish_det_img_quality_, 1, 100);
    this->get_parameter<double>("publish_det_img_scale", publish_det_img_scale_);
    publish_det_img_fps_ = std::max(1, publish_det_img_fps_);
    publish_det_img_scale_ = std::clamp(publish_det_img_scale_, 0.2, 1.0);
    this->get_parameter<bool>("save_data", save_data_);
    this->get_parameter<bool>("save_depth", save_depth_);
    this->get_parameter<bool>("offline_mode", offline_mode_);
    this->get_parameter<std::string>("color_topic", color_topic_);
    this->get_parameter<std::string>("depth_topic", depth_topic_);
    this->get_parameter<std::string>("intrin_topic", intrin_topic_);
    this->get_parameter<std::string>("detection_model_path", detection_model_path);
    std::cout << "detection_model_path origin: " << detection_model_path << std::endl;

    if(!detection_model_path.empty()){
        if(detection_model_path[0] == '/') {
            // absolute path, do nothing
        } else {
            std::string package_path = ament_index_cpp::get_package_share_directory("vision");
            detection_model_path = (std::filesystem::path(package_path) / detection_model_path).string();
        }
    }


    this->get_parameter<std::string>("segmentation_model_path", segmentation_model_path);
    std::cout << "segmentation_model_path origin: " << segmentation_model_path << std::endl;

    if(!segmentation_model_path.empty()){
        if(segmentation_model_path[0] == '/') {
            // absolute path, do nothing
        } else {
            std::string package_path = ament_index_cpp::get_package_share_directory("vision");
            segmentation_model_path = (std::filesystem::path(package_path) / segmentation_model_path).string();
        }
    }
    
    int save_fps = 0;
    this->get_parameter<int>("save_fps", save_fps);
    save_depth_ = save_depth_ && save_data_;
    std::cout << "offline_mode: " << offline_mode_ << std::endl;
    std::cout << "show_det: " << show_det_ << std::endl;
    std::cout << "show_seg: " << show_seg_ << std::endl;
    std::cout << "save_data: " << save_data_ << std::endl;
    std::cout << "save_depth: " << save_depth_ << std::endl;
    std::cout << "save_fps: " << save_fps << std::endl;
    std::cout << "color_topic: " << color_topic_ << std::endl;
    std::cout << "depth_topic: " << depth_topic_ << std::endl;
    std::cout << "intrin_topic: " << intrin_topic_ << std::endl;
    std::cout << "detection_model_path: " << detection_model_path << std::endl;
    std::cout << "segmentation_model_path: " << segmentation_model_path << std::endl;
    save_every_n_frame_ = std::max(1, save_fps > 0 ? 30 / save_fps : 1);
    std::cout << "save_every_n_frame: " << save_every_n_frame_ << std::endl;

    // read camera param
    if (!node["camera"]) {
        throw std::runtime_error("no camera param found here");
    } else {
        if (color_topic_.empty())
        {
            color_topic_ = node["camera"]["color_topic"].as<std::string>();
        }
        if (intrin_topic_.empty())
        {
            intrin_topic_ = node["camera"]["intrin_topic"].as<std::string>();
        }
        if (depth_topic_.empty())
        {
            depth_topic_ = node["camera"]["depth_topic"].as<std::string>();
        }
        intr_ = Intrinsics(node["camera"]["intrin"]);
        base_height_above_foot_ = as_or<float>(node["camera"]["base_height_above_foot"], 0.83F);
        std::cout << "base height above foot: " << base_height_above_foot_ << " m" << std::endl;
    }

    // init detector
    if (!node["detection_model"]) {
        run_log_.Write(RunLogLevel::Error, "检测模型加载=失败 原因=缺少 detection_model 配置");
        throw std::runtime_error("缺少 detection_model 配置");
    } else {
        const std::string model_path = detection_model_path.empty()
            ? as_or<std::string>(node["detection_model"]["model_path"], "") : detection_model_path;
        run_log_.Write(RunLogLevel::Info, "检测模型加载=开始 路径=" + model_path);
        if (model_path.empty() || !std::filesystem::is_regular_file(model_path)) {
            run_log_.Write(RunLogLevel::Error, "检测模型加载=失败 原因=文件不存在 路径=" + model_path);
            throw std::runtime_error("检测模型文件不存在 " + model_path);
        }
        detector_ = YoloV8Detector::CreateYoloV8Detector(node["detection_model"], detection_model_path);
        if (!detector_) {
            run_log_.Write(RunLogLevel::Error, "检测模型加载=失败 路径=" + model_path);
            throw std::runtime_error("Failed to initialize the detection model");
        }
        run_log_.Write(RunLogLevel::Info, "检测模型加载=成功 路径=" + model_path);
        classnames_ = node["detection_model"]["classnames"].as<std::vector<std::string>>();
        // A vision_local.yaml from an older model may omit newly appended classes.
        const auto &class_labels = YoloV8Detector::kClassLabels;
        if (classnames_.size() < class_labels.size()) {
            classnames_.insert(classnames_.end(), class_labels.begin() + classnames_.size(), class_labels.end());
        }
        // detector post processing
        float default_threshold = as_or<float>(node["detection_model"]["confidence_threshold"], 0.2);
        if (node["detection_model"]["post_process"]) {
            enable_post_process_ = true;
            single_ball_assumption_ = as_or<bool>(node["detection_model"]["post_process"]["single_ball_assumption"], false);
            if (node["detection_model"]["post_process"]["confidence_thresholds"]) {
                for (const auto &item : node["detection_model"]["post_process"]["confidence_thresholds"]) {
                    confidence_map_[item.first.as<std::string>()] = item.second.as<float>();
                }
                // set default confidence for other classes
                for (const auto &classname : classnames_) {
                    if (confidence_map_.find(classname) == confidence_map_.end()) {
                        confidence_map_[classname] = classname == "Ball" ? kDefaultBallConfidence : default_threshold;
                    }
                }
            } else {
                std::cout << "all class apply same default threshold: " << default_threshold << std::endl;
            }
        }
    }

    if (!node["segmentation_model"]) {
        run_log_.Write(RunLogLevel::Info, "分割模型加载=未配置");
    } else {
        const std::string model_path = segmentation_model_path.empty()
            ? as_or<std::string>(node["segmentation_model"]["model_path"], "") : segmentation_model_path;
        run_log_.Write(RunLogLevel::Info, "分割模型加载=开始 路径=" + model_path);
        if (!model_path.empty() && std::filesystem::is_regular_file(model_path)) {
            segmentor_ = YoloV8Segmentor::CreateYoloV8Segmentor(node["segmentation_model"], segmentation_model_path);
        }
        run_log_.Write(segmentor_ ? RunLogLevel::Info : RunLogLevel::Warning,
                       std::string(segmentor_ ? "分割模型加载=成功 路径=" : "分割模型加载=失败 路径=") + model_path);
    }

    // add detector_ warmup

    // init data_syncer
    use_depth_ = as_or<bool>(node["use_depth"], false);
    data_syncer_ = std::make_shared<DataSyncer>(use_depth_);
    bool save_data_nonstationary = as_or<bool>(node["misc"]["save_data_nonstationary"], true);
    std::string log_root = std::string(std::getenv("HOME")) + "/Workspace/vision_log/" + getTimeString();
    data_logger_ = save_data_ ? std::make_shared<DataLogger>(log_root, save_data_nonstationary) : nullptr;
    if (data_logger_) {
        data_logger_->LogYAML(node, "vision_local.yaml");
    }
    seg_data_syncer_ = std::make_shared<DataSyncer>(false);


    std::string robot_name = as_or<std::string>(node["robot_name"], "");
    std::string topic_suffix = "";
    if (robot_name.empty()) {
        robot_name = "robot0";
        topic_suffix = "";
    } else {
        topic_suffix = "/" + robot_name;
    }

    // init robot color classifier
    if (node["robot_color_classifier"]) {
        color_classifier_ = std::make_shared<ColorClassifier>();
        color_classifier_->Init(node["robot_color_classifier"]);
    }

    // init pose estimator
    pose_estimator_ = std::make_shared<PoseEstimator>(intr_);
    pose_estimator_->Init(YAML::Node());
    pose_estimator_map_["default"] = pose_estimator_;

    if (node["ball_pose_estimator"]) {
        pose_estimator_map_["ball"] = std::make_shared<BallPoseEstimator>(intr_);
        pose_estimator_map_["ball"]->Init(node["ball_pose_estimator"]);
    }

    if (node["human_like_pose_estimator"]) {
        pose_estimator_map_["human_like"] = std::make_shared<HumanLikePoseEstimator>(intr_);
        pose_estimator_map_["human_like"]->Init(node["human_like_pose_estimator"]);
    }

    if (node["field_marker_pose_estimator"]) {
        pose_estimator_map_["field_marker"] = std::make_shared<FieldMarkerPoseEstimator>(intr_);
        pose_estimator_map_["field_marker"]->Init(node["field_marker_pose_estimator"]);

        line_segment_area_threshold_ = as_or<int>(node["field_marker_pose_estimator"]["line_segment_area_threshold"], 75);
    }

    // init ros related

    if (color_topic_.find("robot0_rgbd_camera") != std::string::npos && !robot_name.empty()) { // sim
        color_topic_ = color_topic_.replace(color_topic_.find("robot0_rgbd_camera"), std::string("robot0_rgbd_camera").length(), robot_name + "_rgbd_camera");
    }
    if (depth_topic_.find("robot0_rgbd_camera") != std::string::npos && !robot_name.empty()) { // sim
        depth_topic_ = depth_topic_.replace(depth_topic_.find("robot0_rgbd_camera"), std::string("robot0_rgbd_camera").length(), robot_name + "_rgbd_camera");
    }
    if (intrin_topic_.find("robot0_rgbd_camera") != std::string::npos && !robot_name.empty()) { // sim
        intrin_topic_ = intrin_topic_.replace(intrin_topic_.find("robot0_rgbd_camera"), std::string("robot0_rgbd_camera").length(), robot_name + "_rgbd_camera");
    }
    

    // Subscribe to camera info to update intrinsics dynamically
    camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        intrin_topic_, rclcpp::QoS(1).best_effort(),
        std::bind(&VisionNode::CameraInfoCallback, this, std::placeholders::_1));
    std::cout << "Subscribing to camera info topic: " << intrin_topic_ << std::endl;

    callback_group_sub_1_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    callback_group_sub_2_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    callback_group_sub_3_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    callback_group_sub_4_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto sub_opt_1 = rclcpp::SubscriptionOptions();
    sub_opt_1.callback_group = callback_group_sub_1_;
    auto sub_opt_2 = rclcpp::SubscriptionOptions();
    sub_opt_2.callback_group = callback_group_sub_2_;
    auto sub_opt_3 = rclcpp::SubscriptionOptions();
    sub_opt_3.callback_group = callback_group_sub_3_;
    auto sub_opt_4 = rclcpp::SubscriptionOptions();
    sub_opt_4.callback_group = callback_group_sub_4_;

    it_ = std::make_shared<image_transport::ImageTransport>(shared_from_this());
    image_transport::TransportHints hints(this, "compressed");
    
    // Subscribe to color image (raw or compressed)
    if (color_topic_.find("compressed") != std::string::npos) {
        std::cout << "Subscribing to compressed color topic: " << color_topic_ << std::endl;
        compressed_color_sub_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
            color_topic_, 1, std::bind(&VisionNode::CompressedColorCallback, this, std::placeholders::_1), sub_opt_1);
    } else {
        std::cout << "Subscribing to raw color topic: " << color_topic_ << std::endl;
        color_sub_ = it_->subscribe(color_topic_, 1, &VisionNode::ColorCallback, this, nullptr, sub_opt_1);
    }
    
    // Subscribe to depth image (raw or compressed)
    if (use_depth_ && depth_topic_.find("compressed") != std::string::npos) {
        std::cout << "Subscribing to compressed depth topic: " << depth_topic_ << std::endl;
        compressed_depth_sub_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
            depth_topic_, 1, std::bind(&VisionNode::CompressedDepthCallback, this, std::placeholders::_1), sub_opt_3);
    } else if (use_depth_) {
        std::cout << "Subscribing to raw depth topic: " << depth_topic_ << std::endl;
        depth_sub_ = it_->subscribe(depth_topic_, 1, &VisionNode::DepthCallback, this, nullptr, sub_opt_3);
    }

    detection_pub_ = this->create_publisher<vision_interface::msg::Detections>("/soccer/detection" + topic_suffix, rclcpp::QoS(1));

    if (node["segmentation_model"]) {
        std::cout << "create sub for segmentor" << std::endl;
        if (color_topic_.find("compressed") != std::string::npos) {
            compressed_color_seg_sub_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
                color_topic_, 1, std::bind(&VisionNode::CompressedSegmentationCallback, this, std::placeholders::_1), sub_opt_2);
        } else {
            color_seg_sub_ = it_->subscribe(color_topic_, 1, &VisionNode::SegmentationCallback, this, nullptr, sub_opt_2);
        }
        field_line_pub_ = this->create_publisher<vision_interface::msg::LineSegments>("/soccer/line_segments" + topic_suffix, rclcpp::QoS(1));
    }
    ball_pub_ = this->create_publisher<vision_interface::msg::Ball>("/soccer/ball" + topic_suffix, rclcpp::QoS(1));
    if (publish_det_img_) {
        detection_img_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
            "/soccer/debug/detection_img" + topic_suffix, rclcpp::QoS(1));
    }

    if (offline_mode_) {
        pose_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>("/soccer/t_eye2foot" + topic_suffix, 10, std::bind(&VisionNode::PoseTFCallBack, this, std::placeholders::_1));
    } else {
        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/robot/head_to_base" + topic_suffix, 10,
            std::bind(&VisionNode::PoseCallBack, this, std::placeholders::_1), sub_opt_4);
        pose_tf_pub_ = this->create_publisher<geometry_msgs::msg::TransformStamped>("/soccer/t_eye2foot" + topic_suffix, rclcpp::QoS(10));
    }
    const auto start_ms = SteadyTimeMs();
    last_rgb_message_ms_.store(start_ms);
    last_depth_ms_.store(start_ms);
    image_watchdog_ = create_wall_timer(std::chrono::seconds(1), [this] { CheckImageStreams(); });
}

void VisionNode::ProcessData(SyncedDataBlock &synced_data, vision_interface::msg::Detections &detection_msg,
                             std::uint64_t frame) {
    static uint64_t detection_frame_count = 0;
    ++detection_frame_count;
    const bool print_camera_positions = (detection_frame_count % 10 == 0);

    double timestamp = synced_data.color_data.timestamp;
    double depth_time_diff = (timestamp - synced_data.depth_data.timestamp) * 1000;
    double pose_time_diff = (timestamp - synced_data.pose_data.timestamp) * 1000;
    if (use_depth_ && depth_time_diff > 40) {
        std::cerr << "color depth time diff: " << depth_time_diff << "ms" << std::endl;
    }
    if (pose_time_diff > 40) {
        std::cerr << "color pose time diff: " << pose_time_diff << " ms" << std::endl;
    }
    cv::Mat color = synced_data.color_data.data;
    cv::Mat depth = synced_data.depth_data.data;

    cv::Mat depth_float;
    if (!depth.empty() && depth.depth() == CV_16U) {
        depth.convertTo(depth_float, CV_32F, 0.001, 0);
    } else {
        depth_float = depth;
    }
    const bool valid_depth_image = !depth_float.empty() && depth_float.type() == CV_32FC1 &&
                                   depth_float.size() == color.size();

    // The received transform maps camera optical coordinates directly to base.
    // Restore camera -> foot for intersections with the ground plane (z = 0).
    Pose p_eye2base = synced_data.pose_data.data;
    Pose p_base2foot(0.0F, 0.0F, base_height_above_foot_, 0.0F, 0.0F, 0.0F);
    Pose p_eye2foot = p_base2foot * p_eye2base;
    Pose p_foot2eye = p_eye2foot.inverse();
    Pose p_foot2base(0.0F, 0.0F, -base_height_above_foot_, 0.0F, 0.0F, 0.0F);
    std::cout << "det: p_eye2foot: \n"
              << p_eye2foot.toCVMat() << std::endl;
    std::cout << "det: p_eye2base: \n"
              << p_eye2base.toCVMat() << std::endl;

    // inference
    auto detections = detector_->Inference(color);
    const auto class_count = YoloV8Detector::kClassLabels.size();
    detections.erase(std::remove_if(detections.begin(), detections.end(),
                                    [class_count](const DetectionRes &detection) {
                                        return detection.class_id < 0 ||
                                               static_cast<size_t>(detection.class_id) >= class_count;
                                    }),
                     detections.end());
    std::size_t ball_candidate_count = 0;
    float highest_ball_confidence = 0.0F;
    std::cout << detections.size() << " objects detected." << std::endl;

    auto get_estimator = [&](const std::string &class_name) {
        if (class_name == "Ball") {
            return pose_estimator_map_.find("ball") != pose_estimator_map_.end() ? pose_estimator_map_["ball"] : pose_estimator_map_["default"];
        } else if (class_name == "Person" || class_name == "Opponent" || class_name == "Goalpost") {
            return pose_estimator_map_.find("human_like") != pose_estimator_map_.end() ? pose_estimator_map_["human_like"] : pose_estimator_map_["default"];
        } else if (class_name.find("Cross") != std::string::npos || class_name == "PenaltyPoint") {
            return pose_estimator_map_.find("field_marker") != pose_estimator_map_.end() ? pose_estimator_map_["field_marker"] : pose_estimator_map_["default"];
        } else {
            return pose_estimator_map_["default"];
        }
    };

    const auto ball_confidence = confidence_map_.find("Ball");
    const float close_ball_confidence = ball_confidence == confidence_map_.end()
        ? kDefaultBallConfidence : ball_confidence->second;
    const float ball_confidence_floor = std::min(close_ball_confidence, kDistantBallConfidence);
    std::vector<soccer_vision::DetectionRes> filtered_detections;
    filtered_detections.reserve(detections.size());
    std::vector<cv::Rect2d> scaled_upper_body_boxes;
    for (const auto &detection : detections) {
        const auto &class_name = YoloV8Detector::kClassLabels[detection.class_id];
        if (class_name == "Ball") {
            ++ball_candidate_count;
            highest_ball_confidence = std::max(highest_ball_confidence, detection.confidence);
            // Discard only balls that cannot pass either distance-dependent threshold.
            if (!(detection.confidence >= ball_confidence_floor)) {
                continue;
            }
        } else if (enable_post_process_ && !confidence_map_.empty() &&
                   detection.confidence < confidence_map_[classnames_[detection.class_id]]) {
            continue;
        }
        if ((class_name == "Person" || class_name == "Opponent") && !detection.bbox.empty()) {
            const auto &bbox = detection.bbox;
            scaled_upper_body_boxes.emplace_back(bbox.x, bbox.y * kPercentScale, bbox.width,
                                                 bbox.height * kUpperBodyHeightPercent);
        }
        filtered_detections.push_back(detection);
    }

    if (single_ball_assumption_) {
        // Try the highest-confidence ball first, then try the next if it fails the position checks.
        const auto first_ball = std::stable_partition(
            filtered_detections.begin(), filtered_detections.end(), [](const DetectionRes &detection) {
                return YoloV8Detector::kClassLabels[detection.class_id] != "Ball";
            });
        std::stable_sort(first_ball, filtered_detections.end(), [](const DetectionRes &a, const DetectionRes &b) {
            return a.confidence > b.confidence;
        });
    }

    // Zero confidence means there is no new ball position in this frame.
    vision_interface::msg::Ball ball_msg;
    ball_msg.header = detection_msg.header;
    ball_msg.x = 0.0;
    ball_msg.y = 0.0;
    ball_msg.confidence = 0.0;
    constexpr double kBallMinX = -0.5;
    constexpr double kBallMaxX = 15.0;
    constexpr double kBallConfMargin = 15.0;
    constexpr double kBallRangeHyst = 1.0;
    bool has_ball_detection = false;
    bool has_ball_pick = false;
    double best_ball_conf = 0.0;
    double best_ball_range = 0.0;
    cv::Rect published_ball_box;
    float published_ball_threshold = 0.0F;
    const char *published_ball_size_check = "N/A";
    const char *published_ball_source = "N/A";

    std::vector<soccer_vision::DetectionRes> detections_for_display;
    for (auto &detection : filtered_detections) {
        vision_interface::msg::DetectedObject detection_obj;

        detection.class_name = detector_->kClassLabels[detection.class_id];
        if (detection.class_name == "PenaltyPoint" || detection.class_name == "Shoe") {
            continue;
        }
        const bool is_ball = detection.class_name == "Ball";
        if (is_ball && single_ball_assumption_ && has_ball_detection) {
            continue;
        }
        if (is_ball && RejectBallBox(detection.bbox, color.size(), scaled_upper_body_boxes)) {
            continue;
        }

        // Estimate a target position directly in camera_optical_frame. The
        // detector runs on the color image, so this requires a depth image that
        // is registered/aligned to that image. A median over the central half
        // of the bounding box is more stable than one centre pixel.
        if (print_camera_positions && detection.class_name == "Ball") {
            cv::Point3f point_camera;
            bool has_camera_position = false;

            if (!depth_float.empty() &&
                depth_float.type() == CV_32FC1 &&
                depth_float.size() == color.size()) {
                cv::Rect image_bounds(0, 0, depth_float.cols, depth_float.rows);
                cv::Rect bbox = detection.bbox & image_bounds;

                if (bbox.width > 0 && bbox.height > 0) {
                    const int margin_x = bbox.width / 4;
                    const int margin_y = bbox.height / 4;
                    cv::Rect sample_roi(
                        bbox.x + margin_x,
                        bbox.y + margin_y,
                        std::max(1, bbox.width - 2 * margin_x),
                        std::max(1, bbox.height - 2 * margin_y));
                    sample_roi &= image_bounds;

                    std::vector<float> valid_depths;
                    valid_depths.reserve(sample_roi.area());
                    for (int v = sample_roi.y; v < sample_roi.y + sample_roi.height; ++v) {
                        for (int u = sample_roi.x; u < sample_roi.x + sample_roi.width; ++u) {
                            const float depth_m = depth_float.at<float>(v, u);
                            if (std::isfinite(depth_m) && depth_m > 0.05F && depth_m < 20.0F) {
                                valid_depths.push_back(depth_m);
                            }
                        }
                    }

                    if (!valid_depths.empty()) {
                        const size_t median_index = valid_depths.size() / 2;
                        std::nth_element(valid_depths.begin(),
                                         valid_depths.begin() + median_index,
                                         valid_depths.end());
                        const float median_depth = valid_depths[median_index];
                        const cv::Point2f target_uv(
                            bbox.x + bbox.width * 0.5F,
                            bbox.y + bbox.height * 0.5F);
                        point_camera = intr_.BackProject(target_uv, median_depth);
                        has_camera_position = true;
                    }
                }
            }

            if (has_camera_position) {
                std::clog << "[camera_optical_frame] class=Ball"
                          << " x=" << point_camera.x << " m"
                          << " y=" << point_camera.y << " m"
                          << " z=" << point_camera.z << " m"
                          << std::endl;
            }
        }
        auto pose_estimator = get_estimator(detection.class_name);
        cv::Point2f selected_uv;
        Pose pose_obj_by_color_foot = pose_estimator->EstimateByColor(p_eye2foot, detection, color, &selected_uv);
        detection_obj.target_uv = {selected_uv.x, selected_uv.y};
        const Pose pose_obj_by_color_base = p_foot2base * pose_obj_by_color_foot;
        detection_obj.position_projection = pose_obj_by_color_base.getTranslationVec();
        const auto &projection = detection_obj.position_projection;
        const double projected_ball_range = is_ball
            ? std::hypot(static_cast<double>(projection[0]), static_cast<double>(projection[1])) : 0.0;
        const bool skip_ball_size = std::isfinite(projected_ball_range) && projected_ball_range > kBallSizeCheckDistance;
        const auto ball_estimator = std::dynamic_pointer_cast<BallPoseEstimator>(pose_estimator);
        const bool near_ball = ball_estimator &&
                               std::isfinite(projected_ball_range) &&
                               projected_ball_range < ball_estimator->filter_distance();
        cv::Point3f center_camera;
        auto ball_fit_status = BallPoseEstimator::CenterFitStatus::Unavailable;
        if (near_ball && !skip_ball_size && valid_depth_image && synced_data.depth_data.timestamp > 0.0 &&
            std::abs(timestamp - synced_data.depth_data.timestamp) <= 0.1) {
            ball_fit_status = ball_estimator->EstimateCenterInCamera(
                detection, color, depth_float, center_camera);
            if (ball_fit_status == BallPoseEstimator::CenterFitStatus::Valid) {
                AdjustEdgeBallCenter(detection, color.size(), intr_, ball_estimator->radius(),
                                     ball_estimator->projected_radius_tolerance(), center_camera);
            }
        }
        // 近球深度拟合失败（包括半径不匹配）时保留检测，回退颜色地面投影。
        // 回退仍检查投影有效性，但不再用球框尺寸拒绝近球；远球尺寸规则保持不变。
        if (ball_estimator && ball_fit_status != BallPoseEstimator::CenterFitStatus::Valid &&
            RejectBallProjection(detection, p_eye2foot, pose_obj_by_color_foot, intr_,
                                 ball_estimator->radius(), ball_estimator->projected_radius_tolerance(),
                                 !near_ball && !skip_ball_size)) {
            continue;
        }
        cv::Point3f near_ball_center_base;
        bool has_near_ball_center_base = false;
        if (near_ball && ball_fit_status == BallPoseEstimator::CenterFitStatus::Valid &&
            std::isfinite(center_camera.x) && std::isfinite(center_camera.y) &&
            std::isfinite(center_camera.z)) {
            if (synced_data.pose_data.timestamp > 0.0 &&
                std::abs(timestamp - synced_data.pose_data.timestamp) <= 0.1) {
                near_ball_center_base = p_eye2base * center_camera;
                has_near_ball_center_base = std::isfinite(near_ball_center_base.x) &&
                                            std::isfinite(near_ball_center_base.y) &&
                                            std::isfinite(near_ball_center_base.z);
            }
        }
        const double bx = has_near_ball_center_base ? near_ball_center_base.x : projection[0];
        const double by = has_near_ball_center_base ? near_ball_center_base.y : projection[1];
        const double ball_range = is_ball ? std::hypot(bx, by) : 0.0;
        const float min_confidence = ball_range > kBallConfidenceDistance
            ? kDistantBallConfidence : close_ball_confidence;
        if (is_ball && (!std::isfinite(ball_range) || !(detection.confidence >= min_confidence))) {
            continue;
        }
        Pose pose_obj_by_depth_foot;
        // EstimateByDepth can also check the fitted ball size within filter_distance().
        if (!near_ball && (!is_ball || valid_depth_image) &&
            (!ball_estimator || !skip_ball_size || projected_ball_range > ball_estimator->filter_distance())) {
            pose_obj_by_depth_foot = pose_estimator->EstimateByDepth(p_eye2foot, detection, color, depth_float);
        }

        if (detection.class_name == "Ball") {
            cv::Point3f position_base;
            cv::Point3f position_camera;
            bool has_depth_position = false;
            if (near_ball) {
                // Use the same adjusted sphere center and head_to_base transform as /ball.
                has_depth_position = has_near_ball_center_base;
                if (has_depth_position) {
                    position_base = near_ball_center_base;
                    position_camera = center_camera;
                }
            } else {
                cv::Point3f depth_position_camera;
                has_depth_position = valid_depth_image && pose_obj_by_depth_foot != Pose();
                if (has_depth_position) {
                    const auto xyz_foot = pose_obj_by_depth_foot.getTranslationVec();
                    has_depth_position = std::all_of(xyz_foot.begin(), xyz_foot.end(),
                                                     [](float value) { return std::isfinite(value); });
                    if (has_depth_position) {
                        depth_position_camera = p_foot2eye *
                            cv::Point3f(xyz_foot[0], xyz_foot[1], xyz_foot[2]);
                    }
                }
                if (!has_depth_position && valid_depth_image) {
                    has_depth_position = EstimateDepthAtPixel(depth_float, selected_uv, intr_,
                                                              depth_position_camera);
                }
                if (has_depth_position) {
                    position_base = p_eye2base * depth_position_camera;
                    position_camera = depth_position_camera;
                }
            }
            if (has_depth_position) {
                detection_obj.position = {position_base.x, position_base.y, position_base.z};
                detection_obj.position_cam = {position_camera.x, position_camera.y, position_camera.z};
                detection_obj.position_confidence = 1;
            } else {
                const float unavailable = std::numeric_limits<float>::quiet_NaN();
                detection_obj.position = {unavailable, unavailable, unavailable};
                detection_obj.position_cam = {unavailable, unavailable, unavailable};
                detection_obj.position_confidence = 0;
            }
        } else if (pose_obj_by_depth_foot == Pose()) {
            // Pose() is the invalid/no-depth sentinel for other classes.
            detection_obj.position = pose_obj_by_depth_foot.getTranslationVec();
        } else {
            const auto xyz_foot = pose_obj_by_depth_foot.getTranslationVec();
            const cv::Point3f point_camera = p_foot2eye *
                cv::Point3f(xyz_foot[0], xyz_foot[1], xyz_foot[2]);
            const cv::Point3f point_base = p_eye2base * point_camera;
            detection_obj.position = {point_base.x, point_base.y, point_base.z};
        }

        auto xyz = p_eye2base.getTranslationVec();
        auto rpy = p_eye2base.getEulerAnglesVec();
        detection_obj.received_pos = {xyz[0], xyz[1], xyz[2],
                                      static_cast<float>(rpy[0] / CV_PI * 180), static_cast<float>(rpy[1] / CV_PI * 180), static_cast<float>(rpy[2] / CV_PI * 180)};

        detection_obj.confidence = detection.confidence * 100;
        detection_obj.xmin = detection.bbox.x;
        detection_obj.ymin = detection.bbox.y;
        detection_obj.xmax = detection.bbox.x + detection.bbox.width;
        detection_obj.ymax = detection.bbox.y + detection.bbox.height;
        detection_obj.label = detection.class_name;

        if (is_ball) {
            const double conf = detection_obj.confidence;
            if (std::isfinite(bx) && std::isfinite(by) &&
                bx >= kBallMinX && bx <= kBallMaxX &&
                (!has_ball_pick || conf > best_ball_conf + kBallConfMargin ||
                 (conf >= best_ball_conf - kBallConfMargin &&
                  ball_range < best_ball_range - kBallRangeHyst))) {
                has_ball_pick = true;
                best_ball_conf = conf;
                best_ball_range = ball_range;
                ball_msg.x = bx;
                ball_msg.y = by;
                ball_msg.confidence = conf;
                published_ball_box = detection.bbox;
                published_ball_threshold = min_confidence;
                published_ball_size_check = !ball_estimator ? "未配置" : skip_ball_size ? "跳过" : "通过";
                published_ball_source = has_near_ball_center_base ? "深度球心" : "RGB地面投影";
            }
        }

        if ((color_classifier_ != nullptr) && (detection.class_name == "Opponent")) {
            // get a crop of the image given detection.bbox
            cv::Mat crop = color(detection.bbox);
            std::string robot_color_str = color_classifier_->Classify(crop);
            // add robot color to detection_obj
            detection_obj.color = robot_color_str;
        }

        // publish detection
        detection_msg.detected_objects.push_back(detection_obj);
        detections_for_display.push_back(detection);
        if (is_ball) {
            has_ball_detection = true;
        }
    }

    if (!has_ball_detection) {
        vision_interface::msg::DetectedObject missing_ball;
        missing_ball.label = "Ball";
        missing_ball.confidence = 0.0;
        missing_ball.position_confidence = 0;
        missing_ball.position = {0.0F, 0.0F, 0.0F};
        missing_ball.position_projection = missing_ball.position;
        const float unavailable = std::numeric_limits<float>::quiet_NaN();
        missing_ball.position_cam = {unavailable, unavailable, unavailable};
        detection_msg.detected_objects.push_back(missing_ball);
    }

    // compute corner points positision
    std::vector<cv::Point2f> corner_uvs = {cv::Point2f(0, 0), cv::Point2f(color.cols - 1, 0),
                                           cv::Point2f(color.cols - 1, color.rows - 1), cv::Point2f(0, color.rows - 1),
                                           cv::Point2f(color.cols / 2.0, color.rows / 2.0)};
    for (auto &uv : corner_uvs) {
        auto corner_pos = CalculatePositionByIntersection(p_eye2foot, uv, intr_);
        detection_msg.corner_pos.push_back(corner_pos.x);
        detection_msg.corner_pos.push_back(corner_pos.y);
    }

    // sync-radar measurements

    // publish msg
    detection_pub_->publish(detection_msg);
    ball_pub_->publish(ball_msg);
    const auto depth_check_ms = SteadyTimeMs();
    const bool depth_stream_timed_out = use_depth_ &&
        depth_check_ms - last_depth_ms_.load() >= kImageStreamTimeoutMs;
    if (use_depth_) last_depth_check_ms_.store(depth_check_ms);
    const char *depth_status = !use_depth_ ? "已关闭" : depth.empty() ? "缺失" :
        !valid_depth_image ? "格式或尺寸无效" : depth_stream_timed_out ? "已配对(流超时)" : "已配对";
    std::ostringstream frame_log;
    frame_log << FramePrefix(frame, &detection_msg.header.stamp, "正常")
              << " 深度=" << depth_status
              << std::fixed << std::setprecision(1) << " 深度时差=";
    if (!depth.empty() && synced_data.depth_data.timestamp > 0.0) {
        frame_log << -depth_time_diff << "ms";
    } else {
        frame_log << "N/A";
    }
    frame_log << " 球框内有效深度=";
    if (has_ball_pick && valid_depth_image) {
        const cv::Rect roi = published_ball_box & cv::Rect(0, 0, depth_float.cols, depth_float.rows);
        if (roi.empty()) {
            frame_log << "N/A";
        } else {
            std::size_t valid_pixels = 0;
            for (int row = roi.y; row < roi.y + roi.height; ++row) {
                const auto *pixels = depth_float.ptr<float>(row);
                valid_pixels += std::count_if(pixels + roi.x, pixels + roi.x + roi.width, [](float depth_m) {
                    return std::isfinite(depth_m) && depth_m > 0.05F && depth_m < 20.0F;
                });
            }
            frame_log << 100.0 * valid_pixels / roi.area() << '%';
        }
    } else {
        frame_log << "N/A";
    }
    WritePoseInfo(frame_log, synced_data.pose_sync);
    frame_log << " 帧结果=已推理 Ball候选=" << ball_candidate_count;
    if (has_ball_pick) {
        frame_log << std::setprecision(2) << " 置信度=" << ball_msg.confidence / 100.0
                  << " 使用阈值=" << published_ball_threshold
                  << " 尺寸检查=" << published_ball_size_check
                  << " 已发布 base_xy=(" << ball_msg.x << ", " << ball_msg.y << ")m"
                  << " 距离=" << best_ball_range << "m 来源=" << published_ball_source;
    } else {
        frame_log << std::setprecision(2) << " 置信度=" << ball_msg.confidence
                  << " 使用阈值=N/A 尺寸检查=N/A 已发布=无球"
                  << " base_xy=(" << ball_msg.x << ", " << ball_msg.y << ")m";
        if (ball_candidate_count > 0) {
            frame_log << std::setprecision(2) << " 最高候选置信度=" << highest_ball_confidence;
        }
    }
    run_log_.Write(RunLogLevel::Info, frame_log.str());
    if (use_depth_ && (!valid_depth_image || depth_stream_timed_out)) {
        LogMissingImageWarning(run_log_, frame, "深度", missing_depth_frames_);
    } else {
        missing_depth_frames_ = 0;
    }
    std::cout << std::endl;

    {
        static double last_pub_time = -1.0;
        static uint64_t count = 0;
        double pub_ts = detection_msg.header.stamp.sec +
                        static_cast<double>(detection_msg.header.stamp.nanosec) * 1e-9;
        if (last_pub_time >= 0.0) {
            double diff_ms = (pub_ts - last_pub_time) * 1000.0;
            std::cout << "[Detections Pub Interval] #" << (count) 
                      << " -> #" << (count + 1) << ": " << diff_ms << " ms" << std::endl;
        }
        last_pub_time = pub_ts;
        count++;
    }

    // Draw only when a local window or a debug image topic is requested.
    if (show_det_ || publish_det_img_) {
        const double img_ts = detection_msg.header.stamp.sec +
                              static_cast<double>(detection_msg.header.stamp.nanosec) * 1e-9;
        const double min_interval = 1.0 / static_cast<double>(publish_det_img_fps_);
        const bool publish_this_frame = publish_det_img_ && detection_img_pub_ &&
            (det_img_last_ts_ < 0.0 || img_ts - det_img_last_ts_ >= min_interval);

        // Keep the local window at the input resolution. The published image
        // can use a smaller canvas while keeping drawn labels legible.
        cv::Mat window_img;
        if (show_det_) {
            window_img = YoloV8Detector::DrawDetection(color, detections_for_display);
            cv::imshow("Detection", window_img);
            cv::waitKey(1);
        }

        if (publish_this_frame) {
            cv::Mat img_out;
            if (publish_det_img_scale_ < 0.999) {
                cv::Mat scaled;
                cv::resize(color, scaled, cv::Size(), publish_det_img_scale_,
                           publish_det_img_scale_, cv::INTER_AREA);
                auto draw_dets = detections_for_display;
                for (auto &d : draw_dets) {
                    d.bbox.x = static_cast<int>(std::lround(d.bbox.x * publish_det_img_scale_));
                    d.bbox.y = static_cast<int>(std::lround(d.bbox.y * publish_det_img_scale_));
                    d.bbox.width = std::max(1, static_cast<int>(std::lround(d.bbox.width * publish_det_img_scale_)));
                    d.bbox.height = std::max(1, static_cast<int>(std::lround(d.bbox.height * publish_det_img_scale_)));
                }
                img_out = YoloV8Detector::DrawDetection(scaled, draw_dets);
            } else {
                img_out = show_det_ ? window_img :
                    YoloV8Detector::DrawDetection(color, detections_for_display);
            }
            std::vector<uchar> jpeg;
            const std::vector<int> encode_params{cv::IMWRITE_JPEG_QUALITY, publish_det_img_quality_};
            if (cv::imencode(".jpg", img_out, jpeg, encode_params)) {
                sensor_msgs::msg::CompressedImage img_msg;
                img_msg.header = detection_msg.header;
                img_msg.format = "jpeg";
                img_msg.data.assign(jpeg.begin(), jpeg.end());
                detection_img_pub_->publish(img_msg);
                det_img_last_ts_ = img_ts;
            }
        }
    }

    if (save_data_) {
        save_cnt_++;
        if (save_cnt_ % save_every_n_frame_ != 0) {
            return;
        } else {
            save_cnt_ = 0;
        }
        // Keep recorded pose files in the historical camera -> foot format.
        SyncedDataBlock log_data = synced_data;
        log_data.pose_data.data = p_eye2foot;
        data_logger_->LogDataBlock(log_data);
    }
}

bool VisionNode::GetSyncedColorData(DataSyncer &syncer, const cv::Mat &image,
                                   const builtin_interfaces::msg::Time &stamp, SyncedDataBlock &synced_data) {
    const ColorDataBlock color_data(image, stamp);
    if (offline_mode_) {
        synced_data = syncer.getSyncedDataBlock(ColorDataBlock(image, color_data.timestamp));
        return true;
    }
    if (color_data.timestamp_ns > 0) {
        synced_data = syncer.getSyncedDataBlock(color_data);
        if (synced_data.pose_data.timestamp_ns > 0) return true;
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Skipping RGB frame without a valid image stamp or a synchronized /robot/head_to_base pose.");
    return false;
}

void VisionNode::CheckImageStreams() {
    const auto now_ms = SteadyTimeMs();
    const auto check_stream = [&](const char *name, const std::string &topic, std::int64_t last_frame_ms,
                                  bool &stream_missing, bool using_frame_warnings) {
        const auto elapsed_ms = now_ms - last_frame_ms;
        const bool missing = elapsed_ms >= kImageStreamTimeoutMs;
        if (missing == stream_missing) return;
        stream_missing = missing;
        const std::string status = std::string(name) + (missing ? "=获取超时 时长=" + std::to_string(elapsed_ms) + "ms"
                                                                : "=已恢复");
        run_log_.Write(missing && !using_frame_warnings ? RunLogLevel::Warning : RunLogLevel::Info,
                       status + " 话题=" + topic);
    };
    check_stream("RGB", color_topic_, last_rgb_message_ms_.load(), rgb_stream_missing_, false);
    if (use_depth_) {
        // With active RGB processing, the per-frame depth warning already covers this outage.
        const auto last_depth_check_ms = last_depth_check_ms_.load();
        const bool checking_depth_per_frame = last_depth_check_ms > 0 &&
            now_ms - last_depth_check_ms < kImageStreamTimeoutMs;
        check_stream("深度", depth_topic_, last_depth_ms_.load(), depth_stream_missing_, checking_depth_per_frame);
    }
}

void VisionNode::LogMissingRgb(std::uint64_t frame, const std::string &frame_result) {
    run_log_.Write(RunLogLevel::Info, frame_result);
    LogMissingImageWarning(run_log_, frame, "RGB", missing_rgb_frames_);
}

void VisionNode::ProcessColorFrame(const cv::Mat &image, const std_msgs::msg::Header &header, std::uint64_t frame) {
    if (image.empty()) {
        LogMissingRgb(frame, FramePrefix(frame, &header.stamp, "空图像") + " 帧结果=跳过");
        return;
    }
    missing_rgb_frames_ = 0;

    SyncedDataBlock synced_data;
    if (!GetSyncedColorData(*data_syncer_, image, header.stamp, synced_data)) {
        std::ostringstream line;
        const bool invalid_stamp = header.stamp.sec < 0 || (header.stamp.sec == 0 && header.stamp.nanosec == 0);
        line << FramePrefix(frame, &header.stamp, invalid_stamp ? "时间戳无效" : "正常")
             << " 深度=未配对";
        WritePoseInfo(line, synced_data.pose_sync);
        line << " 帧结果=跳过";
        run_log_.Write(RunLogLevel::Info, line.str());
        return;
    }

    vision_interface::msg::Detections detection_msg;
    detection_msg.header = header;
    ProcessData(synced_data, detection_msg, frame);
}

void VisionNode::ColorCallback(const sensor_msgs::msg::Image::ConstSharedPtr &msg) {
    last_rgb_message_ms_.store(SteadyTimeMs());
    const auto frame = ++rgb_frame_count_;
    if (!msg) {
        LogMissingRgb(frame, FramePrefix(frame, nullptr, "空消息") + " 帧结果=跳过");
        return;
    }
    if (msg->data.empty()) {
        LogMissingRgb(frame, FramePrefix(frame, &msg->header.stamp, "空图像") + " 帧结果=跳过");
        return;
    }

    cv::Mat img;
    try {
        img = toCVMat(*msg);
        if (!img.empty() && msg->encoding == "rgb8") {
            cv::cvtColor(img, img, cv::COLOR_RGB2BGR);
        }
    } catch (const std::exception &error) {
        LogMissingRgb(frame, FramePrefix(frame, &msg->header.stamp, "解码失败") + " 帧结果=跳过 原因=" + error.what());
        return;
    }
    ProcessColorFrame(img, msg->header, frame);
}

void VisionNode::CompressedColorCallback(const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
    last_rgb_message_ms_.store(SteadyTimeMs());
    const auto frame = ++rgb_frame_count_;
    if (!msg) {
        LogMissingRgb(frame, FramePrefix(frame, nullptr, "空消息") + " 帧结果=跳过");
        return;
    }

    cv::Mat img;
    try {
        img = cv::imdecode(cv::Mat(msg->data), cv::IMREAD_COLOR);
    } catch (const std::exception &error) {
        LogMissingRgb(frame, FramePrefix(frame, &msg->header.stamp, "解码失败") + " 帧结果=跳过 原因=" + error.what());
        return;
    }
    ProcessColorFrame(img, msg->header, frame);
}

void VisionNode::ProcessSegmentationData(SyncedDataBlock &synced_data, vision_interface::msg::LineSegments &field_line_segs_msg) {
    double timestamp = synced_data.color_data.timestamp;
    cv::Mat color = synced_data.color_data.data;
    // Field-line fitting intersects rays with the foot-frame ground plane.
    Pose p_base2foot(0.0F, 0.0F, base_height_above_foot_, 0.0F, 0.0F, 0.0F);
    Pose p_eye2foot = p_base2foot * synced_data.pose_data.data;

    double time_diff = (timestamp - synced_data.pose_data.timestamp) * 1000;
    if (time_diff > 40) {
        std::cerr << "seg: color pose time diff: " << time_diff << " ms" << std::endl;
    }
    std::cout << "seg: p_eye2foot: \n"
              << p_eye2foot.toCVMat() << std::endl;

    // inference
    auto segmentations = segmentor_->Inference(color);
    std::vector<FieldLineSegment> field_line_segs;
    for (auto &seg : segmentations) {
        auto line_segs = FitFieldLineSegments(p_eye2foot, intr_, seg.contour, line_segment_area_threshold_);
        for (auto line_seg : line_segs) {
            float inlier_precentage = static_cast<float>(line_seg.inlier_count) / line_seg.contour_2d_points.size();
            if (inlier_precentage < 0.25) {
                continue;
            }
            field_line_segs_msg.coordinates.push_back(line_seg.end_points_3d[0].x);
            field_line_segs_msg.coordinates.push_back(line_seg.end_points_3d[0].y);
            field_line_segs_msg.coordinates.push_back(line_seg.end_points_3d[1].x);
            field_line_segs_msg.coordinates.push_back(line_seg.end_points_3d[1].y);

            field_line_segs_msg.coordinates_uv.push_back(line_seg.end_points_2d[0].x);
            field_line_segs_msg.coordinates_uv.push_back(line_seg.end_points_2d[0].y);
            field_line_segs_msg.coordinates_uv.push_back(line_seg.end_points_2d[1].x);
            field_line_segs_msg.coordinates_uv.push_back(line_seg.end_points_2d[1].y);

            field_line_segs.push_back(line_seg);
        }
    }
    std::cout << segmentations.size() << " objects segmented." << std::endl;

    field_line_pub_->publish(field_line_segs_msg);
    if (show_seg_) {
        cv::Mat img_out = YoloV8Segmentor::DrawSegmentation(color, segmentations);
        img_out = DrawFieldLineSegments(img_out, field_line_segs);
        cv::imshow("Segmentation", img_out);
        cv::waitKey(1);
    }
}

void VisionNode::SegmentationCallback(const sensor_msgs::msg::Image::ConstSharedPtr &msg) {
    if (!segmentor_) {
        std::cerr << "no segmentor loaded." << std::endl;
        return;
    }
    std::cout << "new color for seg received" << std::endl;
    if (!msg) {
        std::cerr << "empty image message." << std::endl;
        return;
    }

    // cv_bridge::CvImagePtr cv_ptr; // make use of cv_bridge to convert ROS image message to OpenCV cv::Mat format
    cv::Mat img;
    try {
        // cv_ptr = cv_bridge::toCvCopy(msg, msg->encoding);
        img = toCVMat(*msg).clone();
    } catch (std::exception &e) {
        std::cerr << "cv_bridge exception: " << e.what() << std::endl;
        return;
    }

    if (msg->encoding == "rgb8") {
        cv::cvtColor(img, img, cv::COLOR_RGB2BGR);
    }

    vision_interface::msg::LineSegments field_line_segs_msg;
    field_line_segs_msg.header = msg->header;
    SyncedDataBlock synced_data;
    if (!GetSyncedColorData(*seg_data_syncer_, img, msg->header.stamp, synced_data)) return;
    ProcessSegmentationData(synced_data, field_line_segs_msg);
}

void VisionNode::CompressedSegmentationCallback(const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
    if (!segmentor_) {
        std::cerr << "no segmentor loaded." << std::endl;
        return;
    }
    std::cout << "new compressed color for seg received" << std::endl;
    if (!msg) {
        std::cerr << "empty compressed image message." << std::endl;
        return;
    }

    cv::Mat img;
    try {
        img = cv::imdecode(cv::Mat(msg->data), cv::IMREAD_COLOR);
        if (img.empty()) {
            std::cerr << "Failed to decode compressed image" << std::endl;
            return;
        }
    } catch (std::exception &e) {
        std::cerr << "decode exception: " << e.what() << std::endl;
        return;
    }

    vision_interface::msg::LineSegments field_line_segs_msg;
    field_line_segs_msg.header = msg->header;
    SyncedDataBlock synced_data;
    if (!GetSyncedColorData(*seg_data_syncer_, img, msg->header.stamp, synced_data)) return;
    ProcessSegmentationData(synced_data, field_line_segs_msg);
}

void VisionNode::StoreDepthImage(const cv::Mat &image, const builtin_interfaces::msg::Time &stamp) {
    if (image.empty() || (image.depth() != CV_16U && image.depth() != CV_32F)) {
        run_log_.Write(RunLogLevel::Info, "深度=空图像或格式无效 话题=" + depth_topic_);
        return;
    }
    last_depth_ms_.store(SteadyTimeMs());
    data_syncer_->AddDepth(DepthDataBlock(image, stamp));
}

void VisionNode::DepthCallback(const sensor_msgs::msg::Image::ConstSharedPtr &msg) {
    if (!msg) {
        run_log_.Write(RunLogLevel::Info, "深度=空消息 话题=" + depth_topic_);
        return;
    }
    if (msg->data.empty()) {
        run_log_.Write(RunLogLevel::Info, "深度=空图像 话题=" + depth_topic_);
        return;
    }
    cv::Mat img;
    try {
        img = toCVMat(*msg).clone();
    } catch (const std::exception &error) {
        run_log_.Write(RunLogLevel::Info, std::string("深度=解码失败 原因=") + error.what());
        return;
    }
    StoreDepthImage(img, msg->header.stamp);
}

void VisionNode::CompressedDepthCallback(const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
    if (!msg) {
        run_log_.Write(RunLogLevel::Info, "深度=空消息 话题=" + depth_topic_);
        return;
    }
    cv::Mat img;
    try {
        img = cv::imdecode(cv::Mat(msg->data), cv::IMREAD_ANYDEPTH);
    } catch (const std::exception &error) {
        run_log_.Write(RunLogLevel::Info, std::string("深度=解码失败 原因=") + error.what());
        return;
    }
    StoreDepthImage(img, msg->header.stamp);
}

void VisionNode::PoseTFCallBack(const geometry_msgs::msg::TransformStamped::SharedPtr msg) {
    double timestamp = msg->header.stamp.sec + static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
    Pose p_foot2base(0.0F, 0.0F, -base_height_above_foot_, 0.0F, 0.0F, 0.0F);
    Pose p_eye2base = p_foot2base * Pose(*msg);
    data_syncer_->AddPose(PoseDataBlock(p_eye2base, timestamp));
    seg_data_syncer_->AddPose(PoseDataBlock(p_eye2base, timestamp));
}

void VisionNode::PoseCallBack(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
    if (!msg) return;
    const auto &position = msg->pose.position;
    const auto &orientation = msg->pose.orientation;
    Pose p_eye2base(position.x, position.y, position.z,
                    orientation.x, orientation.y, orientation.z, orientation.w);
    const PoseDataBlock pose_data(p_eye2base, msg->header.stamp);
    if (pose_data.timestamp_ns <= 0) return;
    data_syncer_->AddPose(pose_data);
    seg_data_syncer_->AddPose(pose_data);

    if (!offline_mode_) {
        Pose p_base2foot(0.0F, 0.0F, base_height_above_foot_, 0.0F, 0.0F, 0.0F);
        Pose p_eye2foot = p_base2foot * p_eye2base;
        auto tf_msg = p_eye2foot.toRosTFMsg();
        tf_msg.header.stamp = msg->header.stamp;
        tf_msg.header.frame_id = "foot";
        tf_msg.child_frame_id = "camera_optical_frame";

        pose_tf_pub_->publish(tf_msg);
    }
}

void VisionNode::CameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    if (!msg) {
        std::cerr << "empty camera info message." << std::endl;
        return;
    }

    // Track if this is the first update
    static bool first_update = true;
    
    float fx = msg->k[0];
    float fy = msg->k[4];
    float cx = msg->k[2];
    float cy = msg->k[5];

    std::vector<float> distortion_coeffs(msg->d.begin(), msg->d.end());

    // Determine distortion model based on camera type
    Intrinsics::DistortionModel distortion_model;

    if (msg->d.empty())
    {
        distortion_model = Intrinsics::DistortionModel::kNone;
    } else {
        // Heuristic: if distortion coefficients are all zero, treat as no distortion
        float distortion_sum = 0.0;
        for (size_t i = 0; i < msg->d.size(); ++i) {
            distortion_sum += std::abs(msg->d[i]);
        }
        if (distortion_sum < 1e-6) {
            distortion_model = Intrinsics::DistortionModel::kNone;
        } else {
            if (msg->distortion_model == "plumb_bob") {
                distortion_model = Intrinsics::DistortionModel::kInverseBrownConrady;
            } else  {
                distortion_model = Intrinsics::DistortionModel::kBrownConrady;
            }
        }
    }
    // Check if distortion coefficients are effectively zero
    float distortion_sum = 0.0;
    for (auto coeff : distortion_coeffs) {
        distortion_sum += std::abs(coeff);
    }
    
    Intrinsics new_intr;
    if (distortion_sum < 1e-6 || distortion_coeffs.empty()) {
        new_intr = Intrinsics(fx, fy, cx, cy);
        std::cout << "Camera has no distortion" << std::endl;
    } else {
        new_intr = Intrinsics(fx, fy, cx, cy, distortion_coeffs, distortion_model);
        std::cout << "Camera has distortion model: " << static_cast<int>(distortion_model) << std::endl;
    }
    
    // Check if values have changed significantly (or if this is the first update)
    bool should_update = first_update || 
                        std::abs(intr_.fx - fx) > 0.1 || 
                        std::abs(intr_.fy - fy) > 0.1 || 
                        std::abs(intr_.cx - cx) > 0.1 || 
                        std::abs(intr_.cy - cy) > 0.1;
    
    if (should_update) {
        intr_ = new_intr;
        std::cout << "Camera intrinsics updated from topic:" << std::endl;
        std::cout << "  fx=" << fx << ", fy=" << fy << std::endl;
        std::cout << "  cx=" << cx << ", cy=" << cy << std::endl;
        std::cout << "  width=" << msg->width << ", height=" << msg->height << std::endl;
        std::cout << "  distortion_model=" << msg->distortion_model << std::endl;
        if (!distortion_coeffs.empty()) {
            std::cout << "  distortion_coeffs: [";
            for (size_t i = 0; i < distortion_coeffs.size(); ++i) {
                std::cout << distortion_coeffs[i];
                if (i < distortion_coeffs.size() - 1) std::cout << ", ";
            }
            std::cout << "]" << std::endl;
        }
        
        // Recreate all pose estimators with new intrinsics
        pose_estimator_map_.clear();
        
        pose_estimator_ = std::make_shared<PoseEstimator>(intr_);
        pose_estimator_->Init(YAML::Node());
        pose_estimator_map_["default"] = pose_estimator_;
        std::cout << "Created default pose estimator with updated intrinsics" << std::endl;
        
        if (config_node_["ball_pose_estimator"]) {
            pose_estimator_map_["ball"] = std::make_shared<BallPoseEstimator>(intr_);
            pose_estimator_map_["ball"]->Init(config_node_["ball_pose_estimator"]);
            std::cout << "Created ball pose estimator with updated intrinsics" << std::endl;
        }
        
        if (config_node_["human_like_pose_estimator"]) {
            pose_estimator_map_["human_like"] = std::make_shared<HumanLikePoseEstimator>(intr_);
            pose_estimator_map_["human_like"]->Init(config_node_["human_like_pose_estimator"]);
            std::cout << "Created human_like pose estimator with updated intrinsics" << std::endl;
        }
        
        if (config_node_["field_marker_pose_estimator"]) {
            pose_estimator_map_["field_marker"] = std::make_shared<FieldMarkerPoseEstimator>(intr_);
            pose_estimator_map_["field_marker"]->Init(config_node_["field_marker_pose_estimator"]);
            std::cout << "Created field_marker pose estimator with updated intrinsics" << std::endl;
        }
        
        first_update = false;
    }
    
    // After receiving several stable updates, unsubscribe to save resources
    static int received_count = 0;
    received_count++;
    if (received_count >= 5) {
        camera_info_sub_.reset();
        std::cout << "Camera info callback disabled after " << received_count << " messages" << std::endl;
        std::cout << "Final camera intrinsics:" << std::endl << intr_ << std::endl;
    }
}

} // namespace soccer_vision
