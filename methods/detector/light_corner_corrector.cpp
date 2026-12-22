#include "methods/detector/light_corner_corrector.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

namespace auto_aim
{

void LightCornerCorrector::correct_corners(Armor & armor, const cv::Mat & gray_img) const
{
  if (gray_img.empty() || gray_img.channels() != 1) return;

  constexpr double PASS_OPTIMIZE_WIDTH = 3.0;

  auto correct_light = [&](Lightbar & light) {
    if (light.width <= PASS_OPTIMIZE_WIDTH) return;

    const SymmetryAxis axis = find_symmetry_axis(gray_img, light);
    if (!axis.valid) return;

    light.center = axis.centroid;
    light.axis = axis.direction;

    cv::Point2f top_corner;
    if (find_corner(gray_img, light, axis, true, top_corner)) {
      light.top = top_corner;
    }
    cv::Point2f bottom_corner;
    if (find_corner(gray_img, light, axis, false, bottom_corner)) {
      light.bottom = bottom_corner;
    }

    light.top2bottom = light.bottom - light.top;
    light.length = cv::norm(light.top2bottom);
    if (light.length > 1e-6) {
      light.axis = (light.top - light.bottom) / static_cast<float>(light.length);
      light.angle = std::atan2(light.top2bottom.y, light.top2bottom.x);
      light.angle_error = std::abs(light.angle - CV_PI / 2);
      light.tilt_angle = static_cast<float>(
        std::atan2(std::abs(light.top.x - light.bottom.x), std::abs(light.top.y - light.bottom.y)) /
        CV_PI * 180.0);
    }
    light.points = {light.top, light.bottom};
  };

  correct_light(armor.left);
  correct_light(armor.right);
  armor.sync_from_lightbars();
}

SymmetryAxis LightCornerCorrector::find_symmetry_axis(
  const cv::Mat & gray_img, const Lightbar & light) const
{
  constexpr float MAX_BRIGHTNESS = 25.0f;
  constexpr float SCALE = 0.07f;

  SymmetryAxis result;

  cv::Rect light_box = light.rotated_rect.boundingRect();
  light_box.x -= static_cast<int>(light_box.width * SCALE);
  light_box.y -= static_cast<int>(light_box.height * SCALE);
  light_box.width += static_cast<int>(light_box.width * SCALE * 2);
  light_box.height += static_cast<int>(light_box.height * SCALE * 2);

  light_box.x = std::clamp(light_box.x, 0, gray_img.cols - 1);
  light_box.y = std::clamp(light_box.y, 0, gray_img.rows - 1);
  light_box.width = std::min(light_box.width, gray_img.cols - light_box.x);
  light_box.height = std::min(light_box.height, gray_img.rows - light_box.y);

  if (light_box.width <= 0 || light_box.height <= 0) return result;

  cv::Mat roi = gray_img(light_box).clone();
  const float mean_val = static_cast<float>(cv::mean(roi)[0]);
  roi.convertTo(roi, CV_32F);
  cv::normalize(roi, roi, 0.0, MAX_BRIGHTNESS, cv::NORM_MINMAX);

  const cv::Moments moments = cv::moments(roi, false);
  if (moments.m00 <= 1e-6) return result;

  const cv::Point2f centroid =
    cv::Point2f(
      static_cast<float>(moments.m10 / moments.m00),
      static_cast<float>(moments.m01 / moments.m00)) +
    cv::Point2f(static_cast<float>(light_box.x), static_cast<float>(light_box.y));

  std::vector<cv::Point2f> points;
  for (int i = 0; i < roi.rows; ++i) {
    const float * row = roi.ptr<float>(i);
    for (int j = 0; j < roi.cols; ++j) {
      const int repeat = static_cast<int>(std::lround(row[j]));
      for (int k = 0; k < repeat; ++k) {
        points.emplace_back(static_cast<float>(j), static_cast<float>(i));
      }
    }
  }
  if (points.size() < 2) return result;

  cv::Mat points_mat = cv::Mat(points).reshape(1);
  cv::PCA pca(points_mat, cv::Mat(), cv::PCA::DATA_AS_ROW);

  cv::Point2f axis(pca.eigenvectors.at<float>(0, 0), pca.eigenvectors.at<float>(0, 1));
  const float norm = cv::norm(axis);
  if (norm <= 1e-6f) return result;
  axis /= norm;

  if (axis.y > 0.0f) {
    axis = -axis;
  }

  result.centroid = centroid;
  result.direction = axis;
  result.mean_val = mean_val;
  result.valid = true;
  return result;
}

bool LightCornerCorrector::find_corner(
  const cv::Mat & gray_img, const Lightbar & light, const SymmetryAxis & axis, bool is_top,
  cv::Point2f & corner) const
{
  constexpr float START = 0.8f / 2.0f;
  constexpr float END = 1.2f / 2.0f;

  const float L = static_cast<float>(light.length);
  if (L <= 1e-3f) return false;

  auto in_image = [&gray_img](const cv::Point & point) -> bool {
    return point.x >= 0 && point.x < gray_img.cols && point.y >= 0 && point.y < gray_img.rows;
  };

  auto distance = [](float x0, float y0, float x1, float y1) -> float {
    const float dx = x0 - x1;
    const float dy = y0 - y1;
    return std::sqrt(dx * dx + dy * dy);
  };

  const float oper = is_top ? 1.0f : -1.0f;
  const float dx = axis.direction.x * oper;
  const float dy = axis.direction.y * oper;

  std::vector<cv::Point2f> candidates;

  const int n = static_cast<int>(light.width) - 2;
  const int half_n = std::max(0, static_cast<int>(std::round(n / 2.0)));
  for (int i = -half_n; i <= half_n; ++i) {
    const float x0 = axis.centroid.x + L * START * dx + static_cast<float>(i);
    const float y0 = axis.centroid.y + L * START * dy;

    cv::Point2f prev(x0, y0);
    cv::Point2f best_corner(x0, y0);
    float max_brightness_diff = 0.0f;
    bool has_corner = false;

    for (float x = x0 + dx, y = y0 + dy; distance(x, y, x0, y0) < L * (END - START);
         x += dx, y += dy) {
      const cv::Point2f cur(x, y);
      const cv::Point prev_pt(prev);
      const cv::Point cur_pt(cur);
      if (!in_image(prev_pt) || !in_image(cur_pt)) {
        break;
      }

      const float prev_val = static_cast<float>(gray_img.at<uchar>(prev_pt));
      const float cur_val = static_cast<float>(gray_img.at<uchar>(cur_pt));
      const float brightness_diff = prev_val - cur_val;
      if (brightness_diff > max_brightness_diff && prev_val > axis.mean_val) {
        max_brightness_diff = brightness_diff;
        best_corner = prev;
        has_corner = true;
      }

      prev = cur;
    }

    if (has_corner) {
      candidates.emplace_back(best_corner);
    }
  }

  if (candidates.empty()) return false;

  const cv::Point2f sum =
    std::accumulate(candidates.begin(), candidates.end(), cv::Point2f(0.0f, 0.0f));
  corner = sum / static_cast<float>(candidates.size());
  return true;
}

}  // namespace auto_aim
