#ifndef AUTO_AIM__MT_DETECTOR_HPP
#define AUTO_AIM__MT_DETECTOR_HPP

#include <chrono>
#include <opencv2/opencv.hpp>
#include <tuple>

#include "tasks/auto_aim/trt_engine.hpp"
#include "tasks/auto_aim/yolos/yolov5.hpp"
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

private:
#if defined(SP_NX)
  TrtEngine engine_;
  struct Slot
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point t;
    cv::Mat output;
  };
#else
  ov::Core core_;
  ov::CompiledModel compiled_model_;
  struct Slot
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point t;
    ov::InferRequest request;
  };
#endif
  std::string device_;
  YOLO yolo_;

  tools::ThreadSafeQueue<Slot> queue_{
    16, [] { omniscope::log("DEBUG", "[MultiThreadDetector] queue is full!"); }};
};

}  // namespace multithread

}  // namespace auto_aim

#endif  // AUTO_AIM__MT_DETECTOR_HPP
