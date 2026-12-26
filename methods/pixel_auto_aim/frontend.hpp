#ifndef METHODS_PIXEL_AUTO_AIM_FRONTEND_HPP
#define METHODS_PIXEL_AUTO_AIM_FRONTEND_HPP

#include <list>
#include <opencv2/core.hpp>
#include <vector>

#include "methods/armor.hpp"
#include "methods/pixel_auto_aim/camera_model.hpp"
#include "methods/pixel_auto_aim/types.hpp"

namespace pixel_auto_aim
{

struct FrontendOutput
{
  std::vector<PixelArmor2d> armors;
  std::vector<PixelLightbar2d> extra_lightbars;
};

/// 独立前端像素预处理模块：边缘裁切剔除、可选绿灯误检滤除、批量角点去畸变。
class PixelFrontend
{
public:
  PixelFrontend() = default;
  explicit PixelFrontend(const PixelFrontendConfig & config) : config_(config) {}

  void set_config(const PixelFrontendConfig & config) { config_ = config; }
  const PixelFrontendConfig & config() const { return config_; }

  FrontendOutput process(
    const cv::Mat & image, const std::list<auto_aim::Armor> & raw_armors,
    const PixelCameraModel & cam) const;

private:
  PixelFrontendConfig config_;
};

}  // namespace pixel_auto_aim

#endif  // METHODS_PIXEL_AUTO_AIM_FRONTEND_HPP
