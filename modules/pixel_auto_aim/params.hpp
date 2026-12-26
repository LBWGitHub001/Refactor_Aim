#ifndef MODULES_PIXEL_AUTO_AIM_PARAMS_HPP
#define MODULES_PIXEL_AUTO_AIM_PARAMS_HPP

#include <cmath>

#include "methods/params/track_params.hpp"
#include "methods/pixel_auto_aim/types.hpp"
#include "modules/params/assemble.hpp"
#include "modules/params/param_table.hpp"

namespace modules
{

/// 【待测试】纯 2D 像素域自瞄独立参数聚合结构体。
struct PixelAutoAimParams
{
  auto_aim::Calibration calib;
  pixel_auto_aim::PixelFrontendConfig frontend;
  pixel_auto_aim::PixelTrackerConfig tracker;
};

/// 全部 pixel_ekf.* 键均使用 param_or 读取，缺键时与默认配置兼容。
inline PixelAutoAimParams assemble_pixel_auto_aim(const ParamTable & table)
{
  PixelAutoAimParams out;
  out.calib = assemble_calibration(table);
  out.tracker.enemy_color = assemble_target(table).enemy;

  // 前端参数
  out.frontend.image_margin =
    param_or<double>(table, "pixel_ekf.image_margin", out.frontend.image_margin);
  out.frontend.enable_green_light_filter = param_or<bool>(
    table, "pixel_ekf.enable_green_light_filter", out.frontend.enable_green_light_filter);
  out.frontend.green_threshold =
    param_or<int>(table, "pixel_ekf.green_threshold", out.frontend.green_threshold);
  out.frontend.green_min_area =
    param_or<double>(table, "pixel_ekf.green_min_area", out.frontend.green_min_area);

  // 单目标几何与可见性
  auto & r = out.tracker.robot;
  r.radius_forward_min =
    param_or<double>(table, "pixel_ekf.radius_forward_min", r.radius_forward_min);
  r.radius_forward_max =
    param_or<double>(table, "pixel_ekf.radius_forward_max", r.radius_forward_max);
  r.radius_lateral_min =
    param_or<double>(table, "pixel_ekf.radius_lateral_min", r.radius_lateral_min);
  r.radius_lateral_max =
    param_or<double>(table, "pixel_ekf.radius_lateral_max", r.radius_lateral_max);
  r.height_lateral_min =
    param_or<double>(table, "pixel_ekf.height_lateral_min", r.height_lateral_min);
  r.height_lateral_max =
    param_or<double>(table, "pixel_ekf.height_lateral_max", r.height_lateral_max);

  r.default_radius = param_or<double>(table, "pixel_ekf.default_radius", r.default_radius);
  r.outpost_radius = param_or<double>(table, "pixel_ekf.outpost_radius", r.outpost_radius);
  r.base_radius = param_or<double>(table, "pixel_ekf.base_radius", r.base_radius);

  const double yaw_full_deg =
    param_or<double>(table, "pixel_ekf.yaw_full_max_deg", r.yaw_full_max_rad * 180.0 / M_PI);
  const double yaw_part_deg =
    param_or<double>(table, "pixel_ekf.yaw_part_max_deg", r.yaw_part_max_rad * 180.0 / M_PI);
  r.yaw_full_max_rad = yaw_full_deg * M_PI / 180.0;
  r.yaw_part_max_rad = yaw_part_deg * M_PI / 180.0;

  // 连续时间过程噪声谱密度
  r.q_acc_xy = param_or<double>(table, "pixel_ekf.q_acc_xy", r.q_acc_xy);
  r.q_acc_z = param_or<double>(table, "pixel_ekf.q_acc_z", r.q_acc_z);
  r.q_acc_yaw = param_or<double>(table, "pixel_ekf.q_acc_yaw", r.q_acc_yaw);
  r.q_geom_r = param_or<double>(table, "pixel_ekf.q_geom_r", r.q_geom_r);
  r.q_geom_h = param_or<double>(table, "pixel_ekf.q_geom_h", r.q_geom_h);

  // 像素观测噪声与鲁棒门控
  r.pixel_obs_var = param_or<double>(table, "pixel_ekf.pixel_obs_var", r.pixel_obs_var);
  r.nis_gate = param_or<double>(table, "pixel_ekf.nis_gate", r.nis_gate);
  r.huber_k = param_or<double>(table, "pixel_ekf.huber_k", r.huber_k);
  r.max_anchor_corner_err_px =
    param_or<double>(table, "pixel_ekf.max_anchor_corner_err_px", r.max_anchor_corner_err_px);
  r.min_converge_updates =
    param_or<int>(table, "pixel_ekf.min_converge_updates", r.min_converge_updates);
  r.max_converge_cov_xy =
    param_or<double>(table, "pixel_ekf.max_converge_cov_xy", r.max_converge_cov_xy);

  // 多目标管理
  out.tracker.timeout_seconds =
    param_or<double>(table, "pixel_ekf.timeout_seconds", out.tracker.timeout_seconds);
  out.tracker.max_dt_seconds =
    param_or<double>(table, "pixel_ekf.max_dt_seconds", out.tracker.max_dt_seconds);

  return out;
}

}  // namespace modules

#endif  // MODULES_PIXEL_AUTO_AIM_PARAMS_HPP
