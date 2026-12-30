#ifndef MODULES_DETECTOR_FRAME_HPP
#define MODULES_DETECTOR_FRAME_HPP

#include <list>

#include "methods/armor.hpp"
#include "modules/camera/frame.hpp"
#include "tact/core/data/topic.hpp"

namespace modules
{

using ArmorObservations = tact::Topic<"ArmorObservations">;
using SelectedArmors = tact::Topic<"SelectedArmors">;

/// 检测输出：原图加装甲板列表。跟踪要拿图做重投影。
struct ArmorFrame
{
  ImageFrame image;
  std::list<auto_aim::Armor> armors;
  double detect_fps = 0.0;
};

}  // namespace modules

#endif  // MODULES_DETECTOR_FRAME_HPP
