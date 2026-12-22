#ifndef CONTRACTS_IMAGE_HPP
#define CONTRACTS_IMAGE_HPP

#include <chrono>
#include <cstdint>
#include <opencv2/core.hpp>

#include "tact/core/data/topic.hpp"

namespace contracts
{

using RawImage = tact::Topic<"RawImage">;

/// 相机采集帧契约。
struct ImageFrame
{
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp{};
  int id = 0;
  std::uint8_t camera_id = 0;
};

}  // namespace contracts

#endif  // CONTRACTS_IMAGE_HPP
