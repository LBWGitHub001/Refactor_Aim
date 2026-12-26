#pragma once

#include "modules/camera/frame.hpp"
#include "modules/pixel_auto_aim/topics.hpp"
#include "modules/pixel_detector/post/process.hpp"
#include "modules/pixel_detector/preprocess/process.hpp"
#include "modules/pixel_detector/yolo/process.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 【待测试】纯 2D 像素域检测模块：YOLO + Post + PixelFrontendProcess（无逐帧 PnP）。
struct PixelArmorDetector : tact::Module<
                              Host, tact::Listen<"RawImage">, tact::InPort<ImageFrame, "RawImage">,
                              tact::OutPort<PixelArmorFrame, "PixelArmorObservations">>
{
  using Base = tact::Module<
    Host, tact::Listen<"RawImage">, tact::InPort<ImageFrame, "RawImage">,
    tact::OutPort<PixelArmorFrame, "PixelArmorObservations">>;

  PixelArmorYOLOProcess yolo;
  PixelArmorPostProcess post;
  PixelFrontendProcess frontend;

  explicit PixelArmorDetector(Host & parent)
  : Base(parent), yolo(*this), post(*this), frontend(*this)
  {
  }

  void run() override;
};

}  // namespace modules
