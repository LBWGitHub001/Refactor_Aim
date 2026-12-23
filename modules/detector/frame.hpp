#ifndef MODULES_DETECTOR_FRAME_HPP
#define MODULES_DETECTOR_FRAME_HPP

#include <list>

#include "methods/armor.hpp"
#include "modules/camera/frame.hpp"

namespace modules
{

/// 检测输出 → 跟踪（含内置 SelectProcess）。
struct DetToTrack
{
};

/// 检测输出：仅携带轻量帧引用与装甲板列表，原图通过 `ImageFrameTopic`（GSM）按需读取。
struct ArmorFrame
{
  FrameRef ref;
  std::list<auto_aim::Armor> armors;
};

using ArmorObsFrame = ArmorFrame;

}  // namespace modules

#endif  // MODULES_DETECTOR_FRAME_HPP
