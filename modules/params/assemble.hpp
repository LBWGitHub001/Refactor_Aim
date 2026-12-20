#ifndef MODULES_PARAMS_ASSEMBLE_HPP
#define MODULES_PARAMS_ASSEMBLE_HPP

#include <cmath>
#include <stdexcept>
#include <string>

#include "Driver/hikCamera/camera_params.hpp"
#include "Driver/serial_bus/uart_params.hpp"
#include "methods/params/aim_params.hpp"
#include "methods/params/buff_params.hpp"
#include "methods/params/detect_params.hpp"
#include "methods/params/model_params.hpp"
#include "methods/params/planner_params.hpp"
#include "methods/params/sentry_params.hpp"
#include "methods/params/target_params.hpp"
#include "methods/params/track_params.hpp"
#include "modules/params/param_table.hpp"
#include "tools/yaml.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

inline constexpr double kDegToRad = 1.0 / 57.3;

inline auto_aim::RobotParams assemble_robot(const ParamTable & table, const std::string & prefix)
{
  auto_aim::RobotParams out;
  out.radius = param<double>(table, prefix + ".radius");
  out.armor_num = param<int>(table, prefix + ".armor_num");
  out.p0 = param<std::vector<double>>(table, prefix + ".p0");
  return out;
}

/// 按名取出海康相机曝光、增益和设备标识。
inline io::CameraParams assemble_camera(const ParamTable & table)
{
  io::CameraParams out;
  out.camera_name = param<std::string>(table, "camera_name");
  out.exposure_ms = param<double>(table, "exposure_ms");
  out.gain = param<double>(table, "gain");
  out.vid_pid = param<std::string>(table, "vid_pid");
  return out;
}

/// 按名取出串口路径。YAML 没有 `baud_rate` 时与旧云台一致用 115200。
inline io::UartParams assemble_uart(const ParamTable & table)
{
  io::UartParams out;
  out.com_port = param<std::string>(table, "com_port");
  out.baud_rate = param_or<int>(table, "baud_rate", 115200);
  return out;
}

/// 按名组装检测参数。角度键仍是度，这里除以 57.3 得到弧度。
inline auto_aim::DetectParams assemble_detect(const ParamTable & table)
{
  auto_aim::DetectParams out;
  out.yolo_name = param<std::string>(table, "yolo_name");
  out.device = param<std::string>(table, "device");
  if (out.yolo_name != "none") {
    out.classify_model = tools::project_path(param<std::string>(table, "classify_model"));
    const std::string key = out.yolo_name + "_model_path";
    out.model_path = tools::sp_model_path(tools::project_path(param<std::string>(table, key)));
  }
  out.min_confidence = param<double>(table, "min_confidence");
  out.use_traditional = param<bool>(table, "use_traditional");
  out.use_roi = param<bool>(table, "use_roi");
  out.roi_x = param<int>(table, "roi.x");
  out.roi_y = param<int>(table, "roi.y");
  out.roi_width = param<int>(table, "roi.width");
  out.roi_height = param<int>(table, "roi.height");
  out.threshold = param<double>(table, "threshold");
  out.max_angle_error = param<double>(table, "max_angle_error") * kDegToRad;
  out.min_lightbar_ratio = param<double>(table, "min_lightbar_ratio");
  out.max_lightbar_ratio = param<double>(table, "max_lightbar_ratio");
  out.min_lightbar_length = param<double>(table, "min_lightbar_length");
  out.min_armor_ratio = param<double>(table, "min_armor_ratio");
  out.max_armor_ratio = param<double>(table, "max_armor_ratio");
  out.max_side_ratio = param<double>(table, "max_side_ratio");
  out.max_rectangular_error = param<double>(table, "max_rectangular_error") * kDegToRad;
  return out;
}

/// 按名组装相机标定。向量长度与原来的 YAML 转换相同。
inline auto_aim::Calibration assemble_calibration(const ParamTable & table)
{
  auto_aim::Calibration out;
  out.R_gimbal2imubody = param<std::vector<double>>(table, "R_gimbal2imubody");
  out.R_camera2gimbal = param<std::vector<double>>(table, "R_camera2gimbal");
  out.t_camera2gimbal = param<std::vector<double>>(table, "t_camera2gimbal");
  out.camera_matrix = param<std::vector<double>>(table, "camera_matrix");
  out.distort_coeffs = param<std::vector<double>>(table, "distort_coeffs");
  if (
    out.R_gimbal2imubody.size() != 9 || out.R_camera2gimbal.size() != 9 ||
    out.t_camera2gimbal.size() != 3 || out.camera_matrix.size() != 9 ||
    out.distort_coeffs.size() < 5) {
    throw std::runtime_error("跟踪标定向量长度不对");
  }
  return out;
}

/// 按名组装跟踪与 EKF 参数。缺省项与原来的 YAML 转换一致。
inline auto_aim::TrackParams assemble_track(const ParamTable & table)
{
  auto_aim::TrackParams out;
  static_cast<auto_aim::Calibration &>(out) = assemble_calibration(table);
  out.min_detect_count = param<int>(table, "min_detect_count");
  out.max_temp_lost_count = param<int>(table, "max_temp_lost_count");
  out.outpost_max_temp_lost_count = param<int>(table, "outpost_max_temp_lost_count");
  out.ekf.q_xyz_acc_var = param<double>(table, "ekf.q_xyz_acc_var");
  out.ekf.q_yaw_acc_var = param<double>(table, "ekf.q_yaw_acc_var");
  out.ekf.r_yaw = param<double>(table, "ekf.r_yaw");
  out.ekf.r_pitch = param<double>(table, "ekf.r_pitch");
  out.ekf.r_dist_base = param<double>(table, "ekf.r_dist_base");
  out.ekf.r_dist_k = param_or<double>(table, "ekf.r_dist_k", -1.0);
  out.ekf.r_yaw_adaptive_factor = param_or<double>(table, "ekf.r_yaw_adaptive_factor", 50.0);
  out.ekf.m_ax = param_or<double>(table, "ekf.m_ax", 10.0);
  out.ekf.m_ay = param_or<double>(table, "ekf.m_ay", 10.0);
  out.ekf.enable_ego_acc = param_or<bool>(table, "ekf.enable_ego_acc", false) &&
                           std::isfinite(out.ekf.m_ax) && std::isfinite(out.ekf.m_ay) &&
                           out.ekf.m_ax >= 0 && out.ekf.m_ay >= 0;
  if (table.contains("ekf.outpost_jump.enabled")) {
    out.ekf.outpost_anchor_enabled = param_or<bool>(table, "ekf.outpost_jump.enabled", true);
    out.ekf.outpost_anchor_min_count = param_or<int>(table, "ekf.outpost_jump.anchor_min_count", 5);
    out.ekf.outpost_anchor_sigma_gate =
      param_or<double>(table, "ekf.outpost_jump.anchor_sigma_gate", 3.0);
  }
  out.outpost = assemble_robot(table, "ekf.outpost");
  out.base = assemble_robot(table, "ekf.base");
  out.normal = assemble_robot(table, "ekf.normal");
  return out;
}

/// 按名组装规划参数。偏置从度换成弧度。
inline auto_aim::PlannerParams assemble_planner(const ParamTable & table)
{
  auto_aim::PlannerParams out;
  out.yaw_offset = param<double>(table, "yaw_offset") * kDegToRad;
  out.pitch_offset = param<double>(table, "pitch_offset") * kDegToRad;
  out.fire_thresh = param<double>(table, "fire_thresh");
  out.decision_speed = param<double>(table, "decision_speed");
  out.high_speed_delay_time = param<double>(table, "high_speed_delay_time");
  out.low_speed_delay_time = param<double>(table, "low_speed_delay_time");
  out.max_yaw_acc = param<double>(table, "max_yaw_acc");
  out.max_pitch_acc = param<double>(table, "max_pitch_acc");
  out.Q_yaw = param<std::vector<double>>(table, "Q_yaw");
  out.R_yaw = param<std::vector<double>>(table, "R_yaw");
  out.Q_pitch = param<std::vector<double>>(table, "Q_pitch");
  out.R_pitch = param<std::vector<double>>(table, "R_pitch");
  return out;
}

/// 按名组装选板颜色。
inline TargetParams assemble_target(const ParamTable & table)
{
  TargetParams out;
  out.enemy = param<std::string>(table, "enemy_color") == "red" ? auto_aim::red : auto_aim::blue;
  return out;
}

/// 按名组装瞄准与射击参数。偏置和容差从度换成弧度。
inline AimParams assemble_aim(const ParamTable & table)
{
  AimParams out;
  out.yaw_offset = param<double>(table, "yaw_offset") * kDegToRad;
  out.pitch_offset = param<double>(table, "pitch_offset") * kDegToRad;
  out.comming_angle = param<double>(table, "comming_angle") * kDegToRad;
  out.leaving_angle = param<double>(table, "leaving_angle") * kDegToRad;
  out.high_speed_delay_time = param<double>(table, "high_speed_delay_time");
  out.low_speed_delay_time = param<double>(table, "low_speed_delay_time");
  out.decision_speed = param<double>(table, "decision_speed");
  out.first_tolerance = param<double>(table, "first_tolerance") * kDegToRad;
  out.second_tolerance = param<double>(table, "second_tolerance") * kDegToRad;
  out.judge_distance = param<double>(table, "judge_distance");
  out.auto_fire = param<bool>(table, "auto_fire");
  if (table.contains("left_yaw_offset") && table.contains("right_yaw_offset")) {
    out.left_yaw_offset = param<double>(table, "left_yaw_offset") * kDegToRad;
    out.right_yaw_offset = param<double>(table, "right_yaw_offset") * kDegToRad;
  }
  return out;
}

/// 按名组装能量机关瞄准参数。偏置从度换成弧度。
inline BuffParams assemble_buff(const ParamTable & table)
{
  BuffParams out;
  out.yaw_offset = param<double>(table, "yaw_offset") * kDegToRad;
  out.pitch_offset = param<double>(table, "pitch_offset") * kDegToRad;
  out.fire_gap_time = param<double>(table, "fire_gap_time");
  out.predict_time = param<double>(table, "predict_time");
  return out;
}

/// 按名取出能量机关模型路径，并换成工程根下的实际文件。
inline BuffModelParams assemble_buff_model(const ParamTable & table)
{
  BuffModelParams out;
  out.path = tools::sp_model_path(tools::project_path(param<std::string>(table, "model")));
  return out;
}

/// 按名组装哨兵全向相机采集和标定。禁止用其他机器人的键补缺。
inline SentryParams assemble_sentry(const ParamTable & table)
{
  SentryParams out;
  out.camera.image_width = param<double>(table, "image_width");
  out.camera.image_height = param<double>(table, "image_height");
  out.camera.usb_exposure = param<double>(table, "usb_exposure");
  out.camera.usb_frame_rate = param<double>(table, "usb_frame_rate");
  out.camera.usb_gamma = param<double>(table, "usb_gamma");
  out.camera.usb_gain = param<double>(table, "usb_gain");
  out.fov_h = param<double>(table, "fov_h");
  out.fov_v = param<double>(table, "fov_v");
  out.new_fov_h = param<double>(table, "new_fov_h");
  out.new_fov_v = param<double>(table, "new_fov_v");
  out.mode = param<double>(table, "mode");
  out.enemy = param<std::string>(table, "enemy_color") == "red" ? auto_aim::red : auto_aim::blue;
  return out;
}

#ifdef AUTO_AIM_WITH_OMNISCOPE
/// 按名组装 OmniScope 配置。缺键时保留 SDK 结构体默认值。
inline omniscope::RemoteLogger::Config assemble_logger(const ParamTable & table)
{
  omniscope::RemoteLogger::Config cfg;
  cfg.control_port = static_cast<decltype(cfg.control_port)>(
    param_or<int>(table, "remote_logger.control_port", cfg.control_port));
  cfg.enable_remote = param_or<bool>(table, "remote_logger.enable_remote", cfg.enable_remote);
  cfg.enable_local = param_or<bool>(table, "remote_logger.enable_local", cfg.enable_local);
  cfg.log_dir = param_or<std::string>(table, "remote_logger.log_dir", cfg.log_dir);
  cfg.var_buffer_size = static_cast<decltype(cfg.var_buffer_size)>(
    param_or<int>(table, "remote_logger.var_buffer_size", static_cast<int>(cfg.var_buffer_size)));
  cfg.img_buffer_size = static_cast<decltype(cfg.img_buffer_size)>(
    param_or<int>(table, "remote_logger.img_buffer_size", static_cast<int>(cfg.img_buffer_size)));
  cfg.img_width = param_or<int>(table, "remote_logger.img_width", cfg.img_width);
  cfg.img_quality = param_or<int>(table, "remote_logger.img_quality", cfg.img_quality);
  cfg.heartbeat_interval_ms = static_cast<decltype(cfg.heartbeat_interval_ms)>(param_or<int>(
    table, "remote_logger.heartbeat_interval_ms", static_cast<int>(cfg.heartbeat_interval_ms)));
  cfg.sender_name = param_or<std::string>(table, "remote_logger.sender_name", cfg.sender_name);
  cfg.app = param_or<std::string>(table, "remote_logger.app", cfg.app);
  cfg.beacon_interval_ms = static_cast<decltype(cfg.beacon_interval_ms)>(param_or<int>(
    table, "remote_logger.beacon_interval_ms", static_cast<int>(cfg.beacon_interval_ms)));
  cfg.head_timeout_ms = static_cast<decltype(cfg.head_timeout_ms)>(
    param_or<int>(table, "remote_logger.head_timeout_ms", static_cast<int>(cfg.head_timeout_ms)));
  cfg.beacon_port = static_cast<decltype(cfg.beacon_port)>(
    param_or<int>(table, "remote_logger.beacon_port", cfg.beacon_port));
  return cfg;
}
#endif

}  // namespace modules

#endif  // MODULES_PARAMS_ASSEMBLE_HPP
