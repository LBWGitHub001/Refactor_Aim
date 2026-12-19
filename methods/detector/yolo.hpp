#ifndef AUTO_AIM__YOLO_HPP
#define AUTO_AIM__YOLO_HPP

#include <memory>

#include <opencv2/opencv.hpp>

#include "methods/armor.hpp"
#include "methods/params/detect_params.hpp"

namespace auto_aim
{

/// 单帧推理结果。output 独立持有数据，image 保留解析所需的原图或 ROI。
struct ArmorInference
{
  double scale = 1;
  cv::Mat output;
  cv::Mat image;
  int left = 0;
  int top = 0;
};

class YOLOBase
{
 public:
  virtual ~YOLOBase() = default;
  virtual ArmorInference infer(const cv::Mat & img) = 0;

  virtual std::list<Armor> postprocess(ArmorInference & result, int frame_count) = 0;
};

class YOLO
{
 public:
  explicit YOLO(const DetectParams & params, bool debug = true);

  /// 预处理并推理，空图返回空张量。
  ArmorInference infer(const cv::Mat & img) { return yolo_->infer(img); }

  std::list<Armor> detect(const cv::Mat & img, int frame_count = -1);

  std::list<Armor> postprocess(ArmorInference & result, int frame_count);

private:
  std::unique_ptr<YOLOBase> yolo_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_HPP
