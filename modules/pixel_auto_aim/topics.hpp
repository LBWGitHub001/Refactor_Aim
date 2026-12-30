#ifndef MODULES_PIXEL_AUTO_AIM_TOPICS_HPP
#define MODULES_PIXEL_AUTO_AIM_TOPICS_HPP

#include <list>
#include <vector>

#include "methods/armor.hpp"
#include "methods/pixel_auto_aim/types.hpp"
#include "modules/camera/frame.hpp"
#include "tact/core/data/topic.hpp"

namespace modules
{

using PixelArmorObservations = tact::Topic<"PixelArmorObservations">;

/// 【待测试】纯 2D 像素域检测输出载荷：原图、原始装甲板、去畸变像素装甲板与附加灯条。
struct PixelArmorFrame
{
  ImageFrame image;
  std::list<auto_aim::Armor> raw_armors;
  std::vector<pixel_auto_aim::PixelArmor2d> armors;
  std::vector<pixel_auto_aim::PixelLightbar2d> lightbars;
  double detect_fps = 0.0;
};

}  // namespace modules

#endif  // MODULES_PIXEL_AUTO_AIM_TOPICS_HPP
