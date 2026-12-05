#ifndef AUTO_AIM__TRT_ENGINE_HPP
#define AUTO_AIM__TRT_ENGINE_HPP

#include <string>

/// NX 上把 yaml 里的 .xml / .onnx 换成同名 .engine；其它构建原样返回。
inline std::string sp_model_path(std::string path)
{
#if defined(SP_NX)
  const auto slash = path.find_last_of("/\\");
  const auto dot = path.find_last_of('.');
  if (dot != std::string::npos && (slash == std::string::npos || dot > slash)) {
    path.replace(dot, std::string::npos, ".engine");
  }
#endif
  return path;
}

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
