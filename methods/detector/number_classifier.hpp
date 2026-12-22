#ifndef AUTO_AIM__NUMBER_CLASSIFIER_HPP
#define AUTO_AIM__NUMBER_CLASSIFIER_HPP

#include <list>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "methods/armor.hpp"

namespace auto_aim
{

// 移植自 rm_auto_aim::NumberClassifier：
// 透视变换提取装甲板数字 ROI + OTSU 二值化 + LeNet ONNX 分类（BGR 输入）。
class NumberClassifier
{
public:
  NumberClassifier(
    const std::string & model_path, const std::string & label_path, double threshold,
    const std::vector<std::string> & ignore_classes = {"negative"});

  cv::Mat extract_number(const cv::Mat & bgr_img, const Armor & armor) const noexcept;

  void classify(Armor & armor) noexcept;

  void erase_ignore_classes(std::list<Armor> & armors) const noexcept;

  static ArmorName label_to_armor_name(const std::string & label) noexcept;
  static std::string armor_name_to_label(ArmorName name) noexcept;

  double threshold;

private:
  std::mutex mutex_;
  cv::dnn::Net net_;
  std::vector<std::string> class_names_;
  std::vector<std::string> ignore_classes_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__NUMBER_CLASSIFIER_HPP
