#include "trt_session.h"

#include <NvInferRuntime.h>
#include <cuda_runtime_api.h>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace rcss {
namespace {
using namespace nvinfer1;
struct Logger final : ILogger {
    void log(Severity level, const char* text) noexcept override {
        if (level <= Severity::kWARNING) std::cerr << "[TensorRT] " << text << '\n';
    }
};
Logger logger;

void check(cudaError_t error) {
    if (error != cudaSuccess)
        throw std::runtime_error(std::string("TensorRT CUDA: ") + cudaGetErrorString(error));
}

struct Stream {
    cudaStream_t handle{};
    Stream() { check(cudaStreamCreateWithFlags(&handle, cudaStreamNonBlocking)); }
    ~Stream() { cudaStreamDestroy(handle); }
};

struct DeviceFree {
    void operator()(void* p) const { cudaFree(p); }
};

using Shape = std::vector<int64_t>;
const Shape inputShape{1, 3, 640, 640};

std::vector<char> readPlan(const std::string& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    const std::streamoff size = file.tellg();
    if (size <= 0) throw std::runtime_error("missing or empty TensorRT engine: " + path);
    std::vector<char> data(size);
    if (!file.seekg(0).read(data.data(), size))
        throw std::runtime_error("failed to read TensorRT engine: " + path);
    return data;
}
} // namespace

std::string trtTarget() {
    int device, version;
    check(cudaGetDevice(&device));
    cudaDeviceProp props{};
    check(cudaGetDeviceProperties(&props, device));
    check(cudaRuntimeGetVersion(&version));
    return std::string(props.name) + " sm_" + std::to_string(props.major) + std::to_string(props.minor)
        + " CUDA " + std::to_string(version) + " TensorRT " + std::to_string(getInferLibVersion())
        + "." + std::to_string(getInferLibBuildVersion());
}

struct TrtSession::Impl {
    Stream stream;
    std::unique_ptr<IRuntime> runtime{createInferRuntime(logger)};
    std::unique_ptr<ICudaEngine> engine;
    std::unique_ptr<IExecutionContext> context;
    std::vector<std::unique_ptr<void, DeviceFree>> device;
    std::vector<size_t> bytes;
    std::vector<Ort::Value> outputs;

    void bind(const char* name, const Shape& shape, TensorIOMode mode) {
        const auto dims = engine->getTensorShape(name);
        if (engine->getTensorIOMode(name) != mode ||
            engine->getTensorDataType(name) != DataType::kFLOAT ||
            engine->getTensorFormat(name) != TensorFormat::kLINEAR ||
            engine->getTensorLocation(name) != TensorLocation::kDEVICE ||
            dims.nbDims != static_cast<int>(shape.size()) ||
            !std::equal(shape.begin(), shape.end(), dims.d))
            throw std::runtime_error(std::string("unexpected TensorRT tensor: ") + name);

        size_t count = sizeof(float);
        for (auto d : shape) count *= d;
        bytes.push_back(count);
        device.emplace_back();
        void* ptr = nullptr;
        check(cudaMalloc(&ptr, count));
        device.back().reset(ptr);
        if (!context->setTensorAddress(name, ptr))
            throw std::runtime_error(std::string("cannot bind TensorRT tensor: ") + name);
        if (mode == TensorIOMode::kOUTPUT)
            outputs.push_back(Ort::Value::CreateTensor<float>(Ort::AllocatorWithDefaultOptions{},
                                                               shape.data(), shape.size()));
    }

    Impl(const std::string& path, Model model) {
        if (!runtime) throw std::runtime_error("failed to initialize TensorRT");
        const auto plan = readPlan(path);
        engine.reset(runtime->deserializeCudaEngine(plan.data(), plan.size()));
        if (!engine) throw std::runtime_error("incompatible TensorRT engine: " + path);
        const bool det = model == Model::Detection;
        if (engine->getNbIOTensors() != (det ? 2 : 3))
            throw std::runtime_error("unexpected TensorRT I/O count: " + path);
        context.reset(engine->createExecutionContext());
        if (!context) throw std::runtime_error("failed to create TensorRT context: " + path);

        // Bind by name, regardless of the order returned by the plan.
        bind("images", inputShape, TensorIOMode::kINPUT);
        bind("output0", det ? Shape{1, 13, 34000} : Shape{1, 38, 8400}, TensorIOMode::kOUTPUT);
        if (!det) bind("output1", {1, 32, 160, 160}, TensorIOMode::kOUTPUT);

        check(cudaMemsetAsync(device.front().get(), 0, bytes.front(), stream.handle));
        for (int i = 0; i < 5; ++i) execute();
        std::cout << (det ? "[Detection]" : "[Segmentation]")
                  << " TensorRT FP16 enabled: " << path << std::endl;
    }

    void execute() {
        if (!context->enqueueV3(stream.handle)) throw std::runtime_error("TensorRT enqueueV3 failed");
        for (size_t i = 0; i < outputs.size(); ++i)
            check(cudaMemcpyAsync(outputs[i].GetTensorMutableData<float>(), device[i+1].get(),
                                  bytes[i+1], cudaMemcpyDeviceToHost, stream.handle));
        check(cudaStreamSynchronize(stream.handle));
    }
};

TrtSession::TrtSession(const std::string& path, Model model) : impl(std::make_unique<Impl>(path, model)) {}
TrtSession::~TrtSession() = default;

std::vector<Ort::Value>& TrtSession::run(const Ort::Value& input) {
    const auto info = input.GetTensorTypeAndShapeInfo();
    if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || info.GetShape() != inputShape)
        throw std::runtime_error("expected FP32 TensorRT input [1,3,640,640]");
    check(cudaMemcpyAsync(impl->device.front().get(), input.GetTensorData<float>(), impl->bytes.front(),
                          cudaMemcpyHostToDevice, impl->stream.handle));
    impl->execute();
    return impl->outputs;
}
} // namespace rcss
