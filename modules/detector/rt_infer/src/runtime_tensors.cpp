#include "runtime.hpp"

#if RT_INFER_TRT_MAJOR < 10
#error "runtime_tensors.cpp is only compiled for TensorRT 10-11"
#endif

#include <cstring>
#include <fstream>
#include <stdexcept>
#include <vector>

#include <NvInfer.h>
#include <NvInferVersion.h>
#include <cuda_runtime_api.h>

namespace rt_infer
{
namespace
{
class Logger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kWARNING && msg) fprintf(stderr, "[TensorRT] %s\n", msg);
  }
};

int dim_at(const nvinfer1::Dims & dims, int index)
{
  if (index < 0 || index >= dims.nbDims) return 1;
  const int v = dims.d[index];
  return v > 0 ? v : 1;
}

class TensorsRuntime : public Runtime
{
public:
  ~TensorsRuntime() override
  {
    if (d_in_) cudaFree(d_in_);
    if (d_out_) cudaFree(d_out_);
    if (stream_) cudaStreamDestroy(stream_);
    delete context_;
    delete engine_;
    delete runtime_;
  }

  void load(const std::string & path) override
  {
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error("failed to open engine: " + path);
    file.seekg(0, std::ios::end);
    const auto nbytes = static_cast<size_t>(file.tellg());
    file.seekg(0, std::ios::beg);
    std::vector<char> blob(nbytes);
    file.read(blob.data(), static_cast<std::streamsize>(nbytes));

    runtime_ = nvinfer1::createInferRuntime(logger_);
    if (!runtime_) throw std::runtime_error("createInferRuntime failed");
    engine_ = runtime_->deserializeCudaEngine(blob.data(), blob.size());
    if (!engine_) throw std::runtime_error("deserializeCudaEngine failed: " + path);
    context_ = engine_->createExecutionContext();
    if (!context_) throw std::runtime_error("createExecutionContext failed");
    if (cudaStreamCreate(&stream_) != cudaSuccess) throw std::runtime_error("cudaStreamCreate failed");

    const int n = engine_->getNbIOTensors();
    for (int i = 0; i < n; ++i) {
      const char * name = engine_->getIOTensorName(i);
      if (engine_->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT) input_name_ = name;
      else output_name_ = name;
    }
    fprintf(stderr, "[rt_infer] TensorRT %d.%d.%d tensor API\n",
      NV_TENSORRT_MAJOR, NV_TENSORRT_MINOR, NV_TENSORRT_PATCH);
  }

  cv::Mat infer_nchw(const float * data, int c, int h, int w) override
  {
    if (!context_) throw std::runtime_error("TensorRT engine is not loaded");
    const nvinfer1::Dims4 in_dims{1, c, h, w};
    if (!context_->setInputShape(input_name_.c_str(), in_dims)) {
      throw std::runtime_error("setInputShape failed");
    }
    const auto out_dims = context_->getTensorShape(output_name_.c_str());
    int64_t out_count = 1;
    for (int i = 0; i < out_dims.nbDims; ++i) out_count *= dim_at(out_dims, i);
    const size_t need_in = static_cast<size_t>(c) * h * w * sizeof(float);
    const size_t need_out = static_cast<size_t>(out_count) * sizeof(float);
    if (need_in > in_bytes_) {
      if (d_in_) cudaFree(d_in_);
      if (cudaMalloc(&d_in_, need_in) != cudaSuccess) throw std::runtime_error("cudaMalloc input failed");
      in_bytes_ = need_in;
    }
    if (need_out > out_bytes_) {
      if (d_out_) cudaFree(d_out_);
      if (cudaMalloc(&d_out_, need_out) != cudaSuccess) throw std::runtime_error("cudaMalloc output failed");
      out_bytes_ = need_out;
    }
    host_out_.resize(static_cast<size_t>(out_count));
    cudaMemcpyAsync(d_in_, data, need_in, cudaMemcpyHostToDevice, stream_);
    context_->setTensorAddress(input_name_.c_str(), d_in_);
    context_->setTensorAddress(output_name_.c_str(), d_out_);
    if (!context_->enqueueV3(stream_)) throw std::runtime_error("enqueueV3 failed");
    cudaMemcpyAsync(host_out_.data(), d_out_, need_out, cudaMemcpyDeviceToHost, stream_);
    cudaStreamSynchronize(stream_);

    const int rank = out_dims.nbDims;
    int rows = 1;
    int cols = static_cast<int>(out_count);
    if (rank >= 2) {
      rows = dim_at(out_dims, rank - 2);
      cols = dim_at(out_dims, rank - 1);
      if (static_cast<int64_t>(rows) * cols != out_count) {
        rows = 1;
        cols = static_cast<int>(out_count);
      }
    }
    cv::Mat out(rows, cols, CV_32F);
    std::memcpy(out.data, host_out_.data(), need_out);
    return out;
  }

private:
  Logger logger_;
  nvinfer1::IRuntime * runtime_ = nullptr;
  nvinfer1::ICudaEngine * engine_ = nullptr;
  nvinfer1::IExecutionContext * context_ = nullptr;
  cudaStream_t stream_ = nullptr;
  std::string input_name_;
  std::string output_name_;
  void * d_in_ = nullptr;
  void * d_out_ = nullptr;
  size_t in_bytes_ = 0;
  size_t out_bytes_ = 0;
  std::vector<float> host_out_;
};

}  // namespace

std::unique_ptr<Runtime> make_runtime()
{
  return std::make_unique<TensorsRuntime>();
}

}  // namespace rt_infer
