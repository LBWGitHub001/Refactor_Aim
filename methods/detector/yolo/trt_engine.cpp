#include "methods/detector/yolo/trt_engine.hpp"

#if defined(SP_NX)

#include <rt_infer/engine.hpp>

namespace auto_aim
{

struct TrtEngine::Impl
{
  rt_infer::Engine engine;
};

TrtEngine::TrtEngine() : impl_(std::make_unique<Impl>()) {}

TrtEngine::~TrtEngine() = default;

void TrtEngine::load(const std::string & path) { impl_->engine.load(path); }

cv::Mat TrtEngine::infer_nchw(const float * data, int c, int h, int w)
{
  return impl_->engine.infer_nchw(data, c, h, w);
}

cv::Mat TrtEngine::infer_bgr_u8(const cv::Mat & bgr, bool to_rgb, bool div255)
{
  return impl_->engine.infer_bgr_u8(bgr, to_rgb, div255);
}

}  // namespace auto_aim

#endif
