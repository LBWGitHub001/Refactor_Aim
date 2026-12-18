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

  std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> pop();  //暂时不支持yolov8

  std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point> debug_pop();

#if defined(SP_NX)
  struct Slot
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point t;
    cv::Mat output;
  };
#else
  struct Slot
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point t;
    ov::InferRequest request;
  };
#endif

  /// 提交与取结果分开，允许 TacT 在不同模块线程中执行。
  Slot submit(cv::Mat img, std::chrono::steady_clock::time_point t);
  std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point> resolve(Slot slot);

private:
#if defined(SP_NX)
  TrtEngine engine_;
#else
  ov::Core core_;
  ov::CompiledModel compiled_model_;
#endif
  std::string device_;
  YOLO yolo_;

  tools::ThreadSafeQueue<Slot> queue_{
    16, [] { omniscope::log("DEBUG", "[MultiThreadDetector] queue is full!"); }};
};

}  // namespace multithread

}  // namespace auto_aim

#endif  // AUTO_AIM__MT_DETECTOR_HPP
