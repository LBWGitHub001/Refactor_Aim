#ifndef AUTO_AIM__TRT_ENGINE_HPP
#define AUTO_AIM__TRT_ENGINE_HPP

#include <string>

#include "tools/yaml.hpp"

using tools::sp_model_path;

#if defined(SP_NX)

#include <memory>
#include <opencv2/core.hpp>

namespace auto_aim
{

/// 只负责加载 .engine 并执行一次推理。输出是调用方 postprocess 已在用的 CV_32F 矩阵。
class TrtEngine
{
public:
  TrtEngine();
  ~TrtEngine();

  void load(const std::string & path);

  /// u8 BGR HWC。to_rgb / div255 与对应 OpenVINO PPP 一致。
  cv::Mat infer_bgr_u8(const cv::Mat & bgr, bool to_rgb, bool div255);

  /// 已是 NCHW float。
  cv::Mat infer_nchw(const float * data, int c, int h, int w);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace auto_aim

#endif  // SP_NX

#endif
