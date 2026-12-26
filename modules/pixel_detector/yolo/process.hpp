#pragma once

#include <cstdint>
#include <memory>
#include <opencv2/core.hpp>

#include "methods/detector/yolo.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"

namespace modules
{

struct PixelArmorDetector;

/// 预处理和推理。挂在 PixelArmorDetector 上，没有端口和框架线程。
struct PixelArmorYOLOProcess : tact::Process<PixelArmorDetector>
{
  using Base = tact::Process<PixelArmorDetector>;

  tact::ParamReader params;
  auto_aim::DetectParams detect;
  std::uint64_t generation = ~std::uint64_t{0};
  std::unique_ptr<auto_aim::YOLO> model;

  explicit PixelArmorYOLOProcess(PixelArmorDetector & parent) : Base(parent) {}

  void init() override
  {
    this->initParam(params);
    detect = assemble_detect(params.value());
    generation = params.value().generation();
  }

  auto_aim::ArmorInference apply(const cv::Mat & img)
  {
    if (params.value().advanced(generation)) {
      detect = assemble_detect(params.value());
    }
#ifdef AUTO_AIM_WITH_INFER
    if (img.empty() || detect.yolo_name == "none") {
      return {};
    }
    if (!model) {
      model = std::make_unique<auto_aim::YOLO>(detect, false);
    }
    return model->infer(img);
#else
    (void)img;
    return {};
#endif
  }
};

}  // namespace modules
