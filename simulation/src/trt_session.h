#pragma once

#include <onnxruntime_cxx_api.h>
#include <memory>
#include <string>
#include <vector>

namespace rcss {

// The existing vision code owns the image transformation and decoding. Only
// inference runs in TensorRT. Ort::Value is the CPU tensor container on both sides.
class TrtSession {
public:
    enum class Model { Detection, Segmentation };
    TrtSession(const std::string& enginePath, Model model);
    ~TrtSession();

    // Output storage belongs to this session and is reused on the next frame.
    std::vector<Ort::Value>& run(const Ort::Value& input);

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
} // namespace rcss
