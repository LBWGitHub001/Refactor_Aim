#include "methods/detector/number_classifier.hpp"

#include <fmt/format.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include "tools/yaml.hpp"

namespace auto_aim
{
namespace
{

std::string trim(const std::string & s)
{
  const auto first = std::find_if_not(s.begin(), s.end(), [](unsigned char ch) {
    return std::isspace(ch);
  });
  if (first == s.end()) return "";
  const auto last = std::find_if_not(s.rbegin(), s.rend(), [](unsigned char ch) {
    return std::isspace(ch);
  }).base();
  return std::string(first, last);
}

}  // namespace

NumberClassifier::NumberClassifier(
  const std::string & model_path, const std::string & label_path, double threshold,
  const std::vector<std::string> & ignore_classes)
: threshold(threshold), ignore_classes_(ignore_classes)
{
  const std::string resolved_model = tools::project_path(model_path);
  const std::string resolved_label = tools::project_path(label_path);

  if (!std::filesystem::exists(resolved_model)) {
    throw std::runtime_error("NumberClassifier model not found: " + resolved_model);
  }
  if (!std::filesystem::exists(resolved_label)) {
    throw std::runtime_error("NumberClassifier label not found: " + resolved_label);
  }

  net_ = cv::dnn::readNetFromONNX(resolved_model);

  std::ifstream label_file(resolved_label);
  std::string line;
  while (std::getline(label_file, line)) {
    line = trim(line);
    if (!line.empty()) {
      class_names_.push_back(line);
    }
  }
  if (class_names_.empty()) {
    throw std::runtime_error("NumberClassifier label file is empty: " + resolved_label);
  }
}

cv::Mat NumberClassifier::extract_number(
  const cv::Mat & bgr_img, const Armor & armor) const noexcept
{
  static const int light_length = 12;
  static const int warp_height = 28;
  static const int small_armor_width = 32;
  static const int large_armor_width = 54;
  static const cv::Size roi_size(20, 28);
  static const cv::Size input_size(28, 28);

  if (bgr_img.empty()) return cv::Mat();

  cv::Point2f lights_vertices[4] = {
    armor.left.bottom, armor.left.top, armor.right.top, armor.right.bottom};

  const int top_light_y = (warp_height - light_length) / 2 - 1;
  const int bottom_light_y = top_light_y + light_length;
  const int warp_width = (armor.type == ArmorType::small) ? small_armor_width : large_armor_width;

  cv::Point2f target_vertices[4] = {
    cv::Point2f(0.0f, static_cast<float>(bottom_light_y)),
    cv::Point2f(0.0f, static_cast<float>(top_light_y)),
    cv::Point2f(static_cast<float>(warp_width - 1), static_cast<float>(top_light_y)),
    cv::Point2f(static_cast<float>(warp_width - 1), static_cast<float>(bottom_light_y))};

  cv::Mat number_image;
  const cv::Mat transform = cv::getPerspectiveTransform(lights_vertices, target_vertices);
  cv::warpPerspective(bgr_img, number_image, transform, cv::Size(warp_width, warp_height));

  number_image = number_image(cv::Rect(cv::Point((warp_width - roi_size.width) / 2, 0), roi_size));

  // 注意：immTest/auto_aim_ 全链路为 BGR 格式，这里使用 COLOR_BGR2GRAY
  if (number_image.channels() == 3) {
    cv::cvtColor(number_image, number_image, cv::COLOR_BGR2GRAY);
  }
  cv::threshold(number_image, number_image, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
  cv::resize(number_image, number_image, input_size);
  return number_image;
}

void NumberClassifier::classify(Armor & armor) noexcept
{
  if (armor.pattern.empty() || class_names_.empty()) {
    armor.name = ArmorName::not_armor;
    armor.confidence = 0.0;
    armor.classification_result = "negative:0.0%";
    return;
  }

  cv::Mat blob;
  cv::dnn::blobFromImage(armor.pattern, blob, 1.0 / 255.0);

  cv::Mat outputs;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    net_.setInput(blob);
    outputs = net_.forward().clone();
  }

  // lenet.onnx 已包含 Softmax 输出，直接取最大值，不重复执行 Softmax
  double confidence = 0.0;
  cv::Point class_id_point;
  cv::minMaxLoc(outputs.reshape(1, 1), nullptr, &confidence, nullptr, &class_id_point);
  const int label_id = class_id_point.x;
  if (label_id < 0 || static_cast<std::size_t>(label_id) >= class_names_.size()) {
    armor.name = ArmorName::not_armor;
    armor.confidence = 0.0;
    armor.classification_result = "negative:0.0%";
    return;
  }

  const std::string & label = class_names_[static_cast<std::size_t>(label_id)];
  armor.confidence = confidence;
  armor.name = label_to_armor_name(label);
  armor.classification_result = fmt::format("{}:{:.1f}%", label, confidence * 100.0);
}

void NumberClassifier::erase_ignore_classes(std::list<Armor> & armors) const noexcept
{
  armors.remove_if([this](const Armor & armor) {
    if (armor.confidence < threshold) {
      return true;
    }

    if (armor.name == ArmorName::not_armor) {
      return true;
    }

    const std::string label = armor_name_to_label(armor.name);
    for (const auto & ignore_class : ignore_classes_) {
      if (label == ignore_class) {
        return true;
      }
    }

    bool mismatch_armor_type = false;
    if (armor.type == ArmorType::big) {
      mismatch_armor_type =
        (armor.name == ArmorName::outpost || armor.name == ArmorName::two ||
         armor.name == ArmorName::sentry);
    } else if (armor.type == ArmorType::small) {
      mismatch_armor_type = (armor.name == ArmorName::one || armor.name == ArmorName::base);
    }
    return mismatch_armor_type;
  });
}

ArmorName NumberClassifier::label_to_armor_name(const std::string & label) noexcept
{
  // 注意：rm_auto_aim 的 label.txt 顺序为 [1,2,3,4,5,outpost,sentry,base,negative]
  // 与本工程 ArmorName 枚举（sentry=5, outpost=6）不同，必须按字符串显式映射！
  if (label == "1") return ArmorName::one;
  if (label == "2") return ArmorName::two;
  if (label == "3") return ArmorName::three;
  if (label == "4") return ArmorName::four;
  if (label == "5") return ArmorName::five;
  if (label == "outpost") return ArmorName::outpost;
  if (label == "sentry") return ArmorName::sentry;
  if (label == "base") return ArmorName::base;
  return ArmorName::not_armor;
}

std::string NumberClassifier::armor_name_to_label(ArmorName name) noexcept
{
  switch (name) {
    case ArmorName::one:
      return "1";
    case ArmorName::two:
      return "2";
    case ArmorName::three:
      return "3";
    case ArmorName::four:
      return "4";
    case ArmorName::five:
      return "5";
    case ArmorName::outpost:
      return "outpost";
    case ArmorName::sentry:
      return "sentry";
    case ArmorName::base:
      return "base";
    default:
      return "negative";
  }
}

}  // namespace auto_aim
