#ifndef TYPES_IMAGE_FRAME_HPP
#define TYPES_IMAGE_FRAME_HPP

#include <chrono>

#include <opencv2/core.hpp>

namespace types
{

struct ImageFrame
{
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp{};
  int id = 0;
  bool armor_visible = true;
};

}  // namespace types

#endif  // TYPES_IMAGE_FRAME_HPP
