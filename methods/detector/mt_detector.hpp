#ifndef AUTO_AIM__MT_DETECTOR_HPP
#define AUTO_AIM__MT_DETECTOR_HPP

#include <chrono>
#include <opencv2/opencv.hpp>
#include <string>

#include "methods/detector/yolo/trt_engine.hpp"
#include "methods/detector/yolo.hpp"
#include <omniscope/omniscope.hpp>

#if !defined(SP_NX)
#include <openvino/openvino.hpp>
#endif

namespace auto_aim
{
namespace multithread
{

class MultiThreadDetector
{
public:
  explicit MultiThreadDetector(const DetectParams & params);

  /// 请求与本帧的几何变换一起传递，避免跨线程读取下一帧的缩放参数。
  struct Slot
  {
    int id = 0;
    cv::Mat img;
    std::chrono::steady_clock::time_point t{};
    double scale = 1;
    int left = 0;
    int top = 0;
#if defined(SP_NX)
    cv::Mat output;
#else
    ov::InferRequest request;
#endif
  };

  /// 等待异步推理完成。返回的张量视图只在 slot 存活期间有效。
  static ArmorInference wait(Slot & slot);

  Slot submit(cv::Mat img, std::chrono::steady_clock::time_point t);

private:
#if defined(SP_NX)
  TrtEngine engine_;
#else
  ov::Core core_;
  ov::CompiledModel compiled_model_;
#endif
  int input_size_ = 640;
  bool centered_ = false;
  std::string device_;

};

}  // namespace multithread

}  // namespace auto_aim

#endif  // AUTO_AIM__MT_DETECTOR_HPP
