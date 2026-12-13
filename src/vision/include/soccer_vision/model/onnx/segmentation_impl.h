#pragma once

#include "soccer_vision/model/segmentor.h"

#include <string>
#include <vector>
#include <cstdio>
#include <memory>

#include <opencv2/opencv.hpp>

#include <onnxruntime_cxx_api.h>
#ifdef Z01_SIM_TRT
#include "trt_session.h"
#endif

namespace soccer_vision {

class YoloV8SegmentorONNX : public soccer_vision::YoloV8Segmentor {
public:
    YoloV8SegmentorONNX(const std::string &path, const float &conf) :
        soccer_vision::YoloV8Segmentor(path, conf) {
        Init(path);
    }
    ~YoloV8SegmentorONNX();

    void Init(std::string model_path);
    std::vector<soccer_vision::SegmentationRes> Inference(const cv::Mat &img) override;

private:
    template <typename T>
    std::vector<soccer_vision::SegmentationRes> InferenceImpl(const cv::Mat &img);

#ifdef Z01_SIM_TRT
    std::unique_ptr<rcss::TrtSession> trt_;
#else
    Ort::Env env_;
    std::shared_ptr<Ort::Session> session_;
    Ort::RunOptions options_;
    std::vector<const char *> input_node_names_;
    std::vector<const char *> output_node_names_;
#endif
    ONNXTensorElementDataType element_type_;
    void* data_buffer_ = nullptr;

    cv::Size model_input_size_ = {640, 640};  // Will be overridden by model's actual input size
};

} // namespace soccer_vision
