#ifndef AUTO_AIM__LIGHT_CORNER_CORRECTOR_HPP
#define AUTO_AIM__LIGHT_CORNER_CORRECTOR_HPP

#include <opencv2/opencv.hpp>

#include "methods/armor.hpp"

namespace auto_aim
{

struct SymmetryAxis
{
  cv::Point2f centroid;
  cv::Point2f direction;
  float mean_val{0.0f};
  bool valid{false};
};

// 移植自 rm_auto_aim::LightCornerCorrector：
// 先用 PCA 估计灯条亮度对称轴，再沿对称轴搜索最大亮度梯度点作为端点。
class LightCornerCorrector
{
public:
  LightCornerCorrector() noexcept = default;

  void correct_corners(Armor & armor, const cv::Mat & gray_img) const;

private:
  SymmetryAxis find_symmetry_axis(const cv::Mat & gray_img, const Lightbar & light) const;

  bool find_corner(
    const cv::Mat & gray_img, const Lightbar & light, const SymmetryAxis & axis, bool is_top,
    cv::Point2f & corner) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__LIGHT_CORNER_CORRECTOR_HPP
