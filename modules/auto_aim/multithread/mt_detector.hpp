#ifndef AUTO_AIM__MT_DETECTOR_HPP
#define AUTO_AIM__MT_DETECTOR_HPP

#include <chrono>
#include <opencv2/opencv.hpp>
#include <tuple>

#include "modules/detector/yolo/trt_engine.hpp"
#include "modules/detector/yolo/yolov5.hpp"
#include <omniscope/omniscope.hpp>
#include "tools/thread_safe_queue.hpp"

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
  MultiThreadDetector(const std::string & config_path, bool debug = false);

  void push(cv::Mat img, std::chrono::steady_clock::time_point t);

  std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> pop();

  std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point> debug_pop();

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
  YOLO & decoder() { return yolo_; }

  Slot submit(cv::Mat img, std::chrono::steady_clock::time_point t);
  std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point> resolve(Slot slot);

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
  YOLO yolo_;

  tools::ThreadSafeQueue<Slot> queue_{
    16, [] { omniscope::log("DEBUG", "[MultiThreadDetector] queue is full!"); }};
};

}  // namespace multithread

}  // namespace auto_aim

#endif  // AUTO_AIM__MT_DETECTOR_HPP
