#include "methods/detector/yolo.hpp"

#include <stdexcept>

#include "methods/detector/yolo/yolo11.hpp"
#include "methods/detector/yolo/yolotup.hpp"
#include "methods/detector/yolo/yolov5.hpp"
#include "methods/detector/yolo/yolov8.hpp"

namespace auto_aim
{

YOLO::YOLO(const DetectParams & params, bool debug)
{
  if (params.yolo_name == "yolov8") {
    yolo_ = std::make_unique<YOLOV8>(params, debug);
  } else if (params.yolo_name == "yolo11") {
    yolo_ = std::make_unique<YOLO11>(params, debug);
  } else if (params.yolo_name == "yolov5") {
    yolo_ = std::make_unique<YOLOV5>(params, debug);
  } else if (params.yolo_name == "tup") {
    yolo_ = std::make_unique<YOLOTUP>(params, debug);
  } else {
    throw std::runtime_error("Unknown yolo name: " + params.yolo_name + "!");
  }
}

std::list<Armor> YOLO::detect(const cv::Mat & img, int frame_count)
{
  auto result = infer(img);
  return postprocess(result, frame_count);
}

std::list<Armor> YOLO::postprocess(ArmorInference & result, int frame_count)
{
  if (result.output.empty()) return {};
  return yolo_->postprocess(result, frame_count);
}

}  // namespace auto_aim
