#pragma once

#include <algorithm>
#include <cstdint>

#include "methods/target/target.hpp"
#include "modules/pixel_auto_aim/params.hpp"
#include "modules/pixel_auto_aim/topics.hpp"
#include "modules/tact.hpp"

namespace modules
{

struct PixelArmorTracker;

/// 按 enemy_color 过滤 PixelArmorFrame 的像素观测与原始装甲板并排序。
struct PixelFilterProcess : tact::Process<PixelArmorTracker>
{
  using Base = tact::Process<PixelArmorTracker>;

  tact::ParamReader params;
  PixelAutoAimParams cfg;
  std::uint64_t generation = ~std::uint64_t{0};

  explicit PixelFilterProcess(PixelArmorTracker & parent) : Base(parent) {}

  void init() override
  {
    this->initParam(params);
    cfg = assemble_pixel_auto_aim(params.value());
    generation = params.value().generation();
  }

  PixelArmorFrame apply(PixelArmorFrame frame)
  {
    if (params.value().advanced(generation)) {
      cfg = assemble_pixel_auto_aim(params.value());
    }

    const auto enemy = cfg.tracker.enemy_color;
    auto_aim::Target::rank(frame.raw_armors, enemy);

    frame.armors.erase(
      std::remove_if(
        frame.armors.begin(), frame.armors.end(),
        [enemy](const pixel_auto_aim::PixelArmor2d & a) { return a.color != enemy; }),
      frame.armors.end());
    std::stable_sort(
      frame.armors.begin(), frame.armors.end(),
      [](const pixel_auto_aim::PixelArmor2d & a, const pixel_auto_aim::PixelArmor2d & b) {
        return static_cast<int>(a.priority) < static_cast<int>(b.priority);
      });

    frame.lightbars.erase(
      std::remove_if(
        frame.lightbars.begin(), frame.lightbars.end(),
        [enemy](const pixel_auto_aim::PixelLightbar2d & lb) { return lb.color != enemy; }),
      frame.lightbars.end());

    return frame;
  }
};

}  // namespace modules
