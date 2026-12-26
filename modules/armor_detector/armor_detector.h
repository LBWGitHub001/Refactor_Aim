#pragma once

#include "modules/armor_detector/pnp/process.hpp"
#include "modules/armor_detector/post/process.hpp"
#include "modules/armor_detector/yolo/process.hpp"
#include "modules/detector/frame.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 新图像触发：同线程先推理再后处理，把装甲板帧交给选板。
struct ArmorDetector : tact::Module<
                         Host, tact::Listen<"RawImage">, tact::InPort<ImageFrame, "RawImage">,
                         tact::OutPort<ArmorFrame, "ArmorObservations">>
{
  using Base = tact::Module<
    Host, tact::Listen<"RawImage">, tact::InPort<ImageFrame, "RawImage">,
    tact::OutPort<ArmorFrame, "ArmorObservations">>;

  ArmorYOLOProcess yolo;
  ArmorPostProcess post;
  ArmorPnpProcess pnp;

  /// @param parent 装配根
  explicit ArmorDetector(Host & parent) : Base(parent), yolo(*this), post(*this), pnp(*this) {}

  void run() override;
};

}  // namespace modules
