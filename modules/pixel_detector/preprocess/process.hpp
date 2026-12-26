#pragma once

#include <cstdint>
#include <list>
#include <memory>

#include "methods/armor.hpp"
#include "methods/pixel_auto_aim/camera_model.hpp"
#include "methods/pixel_auto_aim/frontend.hpp"
#include "modules/camera/frame.hpp"
#include "modules/pixel_auto_aim/params.hpp"
#include "modules/pixel_auto_aim/topics.hpp"
#include "modules/tact.hpp"

namespace modules
{

struct PixelArmorDetector;

/// 纯 2D 像素前端预处理过程：边缘裁切剔除 + 可选绿灯滤除 + 批量角点去畸变（无逐帧 PnP）。
struct PixelFrontendProcess : tact::Process<PixelArmorDetector>
{
  using Base = tact::Process<PixelArmorDetector>;

  tact::ParamReader params;
  PixelAutoAimParams cfg;
  std::uint64_t generation = ~std::uint64_t{0};
  std::unique_ptr<pixel_auto_aim::PixelCameraModel> cam;
  std::unique_ptr<pixel_auto_aim::PixelFrontend> frontend;

  explicit PixelFrontendProcess(PixelArmorDetector & parent) : Base(parent) {}

  void init() override
  {
    this->initParam(params);
    cfg = assemble_pixel_auto_aim(params.value());
    generation = params.value().generation();
    cam = std::make_unique<pixel_auto_aim::PixelCameraModel>(cfg.calib);
    frontend = std::make_unique<pixel_auto_aim::PixelFrontend>(cfg.frontend);
  }

  PixelArmorFrame apply(const ImageFrame & image, std::list<auto_aim::Armor> raw_armors)
  {
    if (params.value().advanced(generation)) {
      cfg = assemble_pixel_auto_aim(params.value());
      cam->apply_calibration(cfg.calib);
      frontend->set_config(cfg.frontend);
    }

    PixelArmorFrame out;
    out.image = image;
    auto fe = frontend->process(image.img, raw_armors, *cam);
    out.raw_armors = std::move(raw_armors);
    out.armors = std::move(fe.armors);
    out.lightbars = std::move(fe.extra_lightbars);
    return out;
  }
};

}  // namespace modules
