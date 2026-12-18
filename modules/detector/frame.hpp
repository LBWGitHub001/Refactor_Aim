#ifndef MODULES_DETECTOR_FRAME_HPP
#define MODULES_DETECTOR_FRAME_HPP

#include <list>

#include "modules/armor.hpp"
#include "modules/camera/frame.hpp"
#include "modules/detector/yolo/detect_params.hpp"

namespace modules
{

struct TargetToTrack {};

struct DetToTarget
{
};
struct DetectParamsTopic
{
};

/// 检测输出：原图加装甲板列表。跟踪要拿图做重投影。
struct ArmorFrame
{
  ImageFrame image;
  std::list<auto_aim::Armor> armors;
};

}  // namespace modules

#endif  // MODULES_DETECTOR_FRAME_HPP
