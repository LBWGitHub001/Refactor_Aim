#include "runtime.hpp"

#if RT_INFER_TRT_MAJOR >= 10
#error "runtime_bindings.cpp is only compiled for TensorRT 7-9"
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

void destroy_obj(nvinfer1::IExecutionContext * p) { if (p) p->destroy(); }
void destroy_obj(nvinfer1::ICudaEngine * p) { if (p) p->destroy(); }
void destroy_obj(nvinfer1::IRuntime * p) { if (p) p->destroy(); }

class BindingsRuntime : public Runtime
{
public:
  ~BindingsRuntime() override
  {
    if (d_in_) cudaFree(d_in_);
    if (d_out_) cudaFree(d_out_);
    if (stream_) cudaStreamDestroy(stream_);
    destroy_obj(context_);
    destroy_obj(engine_);
    destroy_obj(runtime_);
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
#if RT_INFER_TRT_MAJOR < 8
    engine_ = runtime_->deserializeCudaEngine(blob.data(), blob.size(), nullptr);
#else
    engine_ = runtime_->deserializeCudaEngine(blob.data(), blob.size());
#endif
    if (!engine_) throw std::runtime_error("deserializeCudaEngine failed: " + path);
    context_ = engine_->createExecutionContext();
    if (!context_) throw std::runtime_error("createExecutionContext failed");
    if (cudaStreamCreate(&stream_) != cudaSuccess) throw std::runtime_error("cudaStreamCreate failed");

    const int n = engine_->getNbBindings();
    bindings_.assign(static_cast<size_t>(n), nullptr);
    for (int i = 0; i < n; ++i) {
      if (engine_->bindingIsInput(i)) input_index_ = i;
      else output_index_ = i;
    }
    fprintf(stderr, "[rt_infer] TensorRT %d.%d.%d bindings API\n",
      NV_TENSORRT_MAJOR, NV_TENSORRT_MINOR, NV_TENSORRT_PATCH);
  }

  cv::Mat infer_nchw(const float * data, int c, int h, int w) override
  {
    if (!context_) throw std::runtime_error("TensorRT engine is not loaded");
    const nvinfer1::Dims4 in_dims{1, c, h, w};
    context_->setBindingDimensions(input_index_, in_dims);
    nvinfer1::Dims out_dims = context_->getBindingDimensions(output_index_);
    if (out_dims.nbDims <= 0) out_dims = engine_->getBindingDimensions(output_index_);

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
    bindings_[static_cast<size_t>(input_index_)] = d_in_;
    bindings_[static_cast<size_t>(output_index_)] = d_out_;
    cudaMemcpyAsync(d_in_, data, need_in, cudaMemcpyHostToDevice, stream_);
    if (!context_->enqueueV2(bindings_.data(), stream_, nullptr)) {
      throw std::runtime_error("enqueueV2 failed");
    }
    cudaMemcpyAsync(host_out_.data(), d_out_, need_out, cudaMemcpyDeviceToHost, stream_);
    cudaStreamSynchronize(stream_);
    return pack(out_dims, out_count, need_out);
  }

private:
  cv::Mat pack(const nvinfer1::Dims & out_dims, int64_t out_count, size_t need_out)
  {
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

  Logger logger_;
  nvinfer1::IRuntime * runtime_ = nullptr;
  nvinfer1::ICudaEngine * engine_ = nullptr;
  nvinfer1::IExecutionContext * context_ = nullptr;
  cudaStream_t stream_ = nullptr;
  std::vector<void *> bindings_;
  int input_index_ = 0;
  int output_index_ = 1;
  void * d_in_ = nullptr;
  void * d_out_ = nullptr;
  size_t in_bytes_ = 0;
  size_t out_bytes_ = 0;
  std::vector<float> host_out_;
};

}  // namespace

std::unique_ptr<Runtime> make_runtime()
{
  return std::make_unique<BindingsRuntime>();
}

}  // namespace rt_infer
