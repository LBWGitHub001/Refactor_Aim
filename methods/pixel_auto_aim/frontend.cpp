#include "methods/pixel_auto_aim/frontend.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace pixel_auto_aim
{
namespace
{
bool is_building_armor(auto_aim::ArmorName name)
{
  return name == auto_aim::ArmorName::outpost || name == auto_aim::ArmorName::base;
}

bool detect_green_light_y(
  const cv::Mat & image, const cv::Rect & armor_bbox, int green_threshold, double min_area,
  double & out_y)
{
  if (image.empty() || image.channels() != 3) return false;
  const int roi_x0 = std::max(0, armor_bbox.x - armor_bbox.width / 2);
  const int roi_x1 = std::min(image.cols, armor_bbox.x + armor_bbox.width + armor_bbox.width / 2);
  const int roi_h = std::max(armor_bbox.height * 2, 40);
  const int roi_y1 = std::clamp(armor_bbox.y, 0, image.rows);
  const int roi_y0 = std::max(0, roi_y1 - roi_h);
  if (roi_x1 <= roi_x0 || roi_y1 <= roi_y0) return false;

  const cv::Mat roi = image(cv::Rect(roi_x0, roi_y0, roi_x1 - roi_x0, roi_y1 - roi_y0));
  cv::Mat mask(roi.rows, roi.cols, CV_8UC1);
  for (int r = 0; r < roi.rows; ++r) {
    const cv::Vec3b * src = roi.ptr<cv::Vec3b>(r);
    uchar * dst = mask.ptr<uchar>(r);
    for (int c = 0; c < roi.cols; ++c) {
      const int diff = static_cast<int>(src[c][1]) -
                       std::max(static_cast<int>(src[c][2]), static_cast<int>(src[c][0]));
      dst[c] = (diff > green_threshold) ? 255 : 0;
    }
  }

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  double best_area = 0.0;
  double best_y = 0.0;
  for (const auto & contour : contours) {
    const double area = cv::contourArea(contour);
    if (area < min_area) continue;
    const double perimeter = cv::arcLength(contour, true);
    if (perimeter <= 1e-6) continue;
    const double circularity = 4.0 * M_PI * area / (perimeter * perimeter);
    if (circularity < 0.45) continue;
    if (area > best_area) {
      const cv::Moments m = cv::moments(contour);
      if (m.m00 > 1e-6) {
        best_area = area;
        best_y = static_cast<double>(roi_y0) + m.m01 / m.m00;
      }
    }
  }

  if (best_area <= 0.0) return false;
  out_y = best_y;
  return true;
}
}  // namespace

FrontendOutput PixelFrontend::process(
  const cv::Mat & image, const std::list<auto_aim::Armor> & raw_armors,
  const PixelCameraModel & cam) const
{
  FrontendOutput out;
  if (raw_armors.empty()) return out;

  std::vector<const auto_aim::Armor *> kept;
  kept.reserve(raw_armors.size());

  const bool check_margin = !image.empty() && config_.image_margin > 0.0;
  const double margin = config_.image_margin;

  for (const auto & armor : raw_armors) {
    if (armor.points.size() != 4) continue;

    bool all_finite = true;
    bool in_bounds = true;
    float min_x = armor.points[0].x;
    float max_x = armor.points[0].x;
    float min_y = armor.points[0].y;
    float max_y = armor.points[0].y;

    for (const auto & pt : armor.points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
        all_finite = false;
        break;
      }
      if (
        check_margin &&
        (pt.x < margin || pt.x > static_cast<double>(image.cols) - margin || pt.y < margin ||
         pt.y > static_cast<double>(image.rows) - margin)) {
        in_bounds = false;
        break;
      }
      min_x = std::min(min_x, pt.x);
      max_x = std::max(max_x, pt.x);
      min_y = std::min(min_y, pt.y);
      max_y = std::max(max_y, pt.y);
    }
    if (!all_finite || !in_bounds) continue;

    // 可选前哨站 / 基地绿灯误检过滤
    if (
      config_.enable_green_light_filter && is_building_armor(armor.name) && !image.empty() &&
      image.channels() == 3) {
      const cv::Rect bbox(
        static_cast<int>(std::floor(min_x)), static_cast<int>(std::floor(min_y)),
        static_cast<int>(std::ceil(max_x - min_x)), static_cast<int>(std::ceil(max_y - min_y)));
      double green_y = 0.0;
      if (detect_green_light_y(
            image, bbox, config_.green_threshold, config_.green_min_area, green_y)) {
        // bl.y < green_light_y 表示整块误检板在绿灯上方
        if (static_cast<double>(armor.points[3].y) < green_y) {
          continue;
        }
      }
    }

    kept.push_back(&armor);
  }

  if (kept.empty()) return out;

  // 批量角点去畸变
  std::vector<cv::Point2f> all_raw;
  all_raw.reserve(kept.size() * 4);
  for (const auto * armor : kept) {
    for (int i = 0; i < 4; ++i) {
      all_raw.push_back(armor->points[static_cast<std::size_t>(i)]);
    }
  }
  const auto all_undist = cam.undistort_points(all_raw);

  out.armors.reserve(kept.size());
  for (std::size_t idx = 0; idx < kept.size(); ++idx) {
    const auto & src = *kept[idx];
    PixelArmor2d pa;
    pa.color = src.color;
    pa.name = src.name;
    pa.type = src.type;
    pa.priority = src.priority;
    pa.confidence = src.confidence;
    for (int k = 0; k < 4; ++k) {
      const std::size_t off = idx * 4 + static_cast<std::size_t>(k);
      pa.raw_points[static_cast<std::size_t>(k)] = {
        static_cast<double>(all_raw[off].x), static_cast<double>(all_raw[off].y)};
      pa.undist_points[static_cast<std::size_t>(k)] = all_undist[off];
    }
    out.armors.push_back(pa);
  }

  return out;
}

}  // namespace pixel_auto_aim
