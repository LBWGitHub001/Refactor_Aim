#ifndef AUTO_AIM__CLASSIFIER_HPP
#define AUTO_AIM__CLASSIFIER_HPP

#include <opencv2/opencv.hpp>
#include "methods/detector/yolo/trt_engine.hpp"
#if !defined(SP_NX)
#include <openvino/openvino.hpp>
#endif
#include <string>

#include "methods/params/detect_params.hpp"
#include "methods/armor.hpp"

namespace auto_aim
{
class Classifier
{
public:
  explicit Classifier(const DetectParams & params);

  void classify(Armor & armor);

  void ovclassify(Armor & armor);

private:
  cv::dnn::Net net_;
#if defined(SP_NX)
  TrtEngine engine_;
#else
  ov::Core core_;
  ov::CompiledModel compiled_model_;
#endif
};

}  // namespace auto_aim

#endif  // AUTO_AIM__CLASSIFIER_HPP