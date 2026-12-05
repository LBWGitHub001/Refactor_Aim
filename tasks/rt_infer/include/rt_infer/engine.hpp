#ifndef RT_INFER__ENGINE_HPP
#define RT_INFER__ENGINE_HPP

#include <memory>
#include <string>

#include <opencv2/core.hpp>

namespace rt_infer
{

struct Version
{
  int major = 0;
  int minor = 0;
  int patch = 0;
};

/// 编译这个库时读到的 TensorRT 版本（来自 NvInferVersion.h）。
Version compiled_version();

class Engine
{
public:
  Engine();
  ~Engine();

  void load(const std::string & path);
  cv::Mat infer_nchw(const float * data, int c, int h, int w);
  cv::Mat infer_bgr_u8(const cv::Mat & bgr, bool to_rgb, bool div255);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rt_infer

#endif
