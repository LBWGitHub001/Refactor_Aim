#include "rt_infer/engine.hpp"

#include "runtime.hpp"

#include <stdexcept>
#include <vector>

namespace rt_infer
{

Version compiled_version()
{
  return {RT_INFER_TRT_MAJOR, RT_INFER_TRT_MINOR, RT_INFER_TRT_PATCH};
}

struct Engine::Impl
{
  std::unique_ptr<Runtime> runtime = make_runtime();
};

Engine::Engine() : impl_(std::make_unique<Impl>()) {}

Engine::~Engine() = default;

void Engine::load(const std::string & path) { impl_->runtime->load(path); }

cv::Mat Engine::infer_nchw(const float * data, int c, int h, int w)
{
  return impl_->runtime->infer_nchw(data, c, h, w);
}

cv::Mat Engine::infer_bgr_u8(const cv::Mat & bgr, bool to_rgb, bool div255)
{
  if (bgr.empty() || bgr.type() != CV_8UC3) {
    throw std::runtime_error("TensorRT input must be CV_8UC3");
  }
  const int h = bgr.rows;
  const int w = bgr.cols;
  std::vector<float> nchw(static_cast<size_t>(3) * h * w);
  const float scale = div255 ? (1.f / 255.f) : 1.f;
  for (int y = 0; y < h; ++y) {
    const auto * row = bgr.ptr<uint8_t>(y);
    for (int x = 0; x < w; ++x) {
      const float b = row[x * 3 + 0] * scale;
      const float g = row[x * 3 + 1] * scale;
      const float r = row[x * 3 + 2] * scale;
      const int i = y * w + x;
      if (to_rgb) {
        nchw[i] = r;
        nchw[h * w + i] = g;
        nchw[2 * h * w + i] = b;
      } else {
        nchw[i] = b;
        nchw[h * w + i] = g;
        nchw[2 * h * w + i] = r;
      }
    }
  }
  return infer_nchw(nchw.data(), 3, h, w);
}

}  // namespace rt_infer
