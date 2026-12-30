#ifndef MODULES_TRACKER_TELEMETRY_HPP
#define MODULES_TRACKER_TELEMETRY_HPP

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include "methods/tracker/track_state.hpp"

namespace modules
{

/// 精简实时曲线：仅保留核心运动学状态与 IMM 模式权重。
inline void append_ekf_plot(nlohmann::json & data, const auto_aim::TrackState & t)
{
  const auto x = t.ekf_x();
  if (x.size() >= 8) {
    data["target_x"] = x[0];
    data["target_vx"] = x[1];
    data["target_y"] = x[2];
    data["target_vy"] = x[3];
    data["target_z"] = x[4];
    data["target_vz"] = x[5];
    data["target_yaw"] = x[6];
    data["target_yaw_vel"] = x[7];
  }
  const auto imm = t.imm_diagnostics();
  data["mu_cv"] = imm.mu_cv;
  data["mu_ca"] = imm.mu_ca;
}

/// 离线缓存（写入 .rlog 但不画曲线）：几何参数、加速度、协方差对角线、IMM 诊断、
/// 卡方/残差与前哨站定锚状态。
inline void append_ekf_cache(nlohmann::json & data, const auto_aim::TrackState & t)
{
  const auto x = t.ekf_x();
  if (x.size() >= 15) {
    data["target_r0"] = x[8];
    data["target_r1"] = x[9];
    data["target_r2"] = x[10];
    data["target_r3"] = x[11];
    data["target_h1"] = x[12];
    data["target_h2"] = x[13];
    data["target_h3"] = x[14];
  }
  if (x.size() >= 18) {
    data["target_ax"] = x[15];
    data["target_ay"] = x[16];
    data["target_az"] = x[17];
  } else {
    const Eigen::Vector3d a = t.imm_accel();
    data["target_ax"] = a.x();
    data["target_ay"] = a.y();
    data["target_az"] = a.z();
  }

  const auto & ekf_obj = t.ekf();
  if (ekf_obj.P.rows() >= 15 && ekf_obj.P.cols() >= 15) {
    const Eigen::VectorXd p_diag = ekf_obj.P.diagonal();
    data["ekf_P_x"] = p_diag[0];
    data["ekf_P_vx"] = p_diag[1];
    data["ekf_P_y"] = p_diag[2];
    data["ekf_P_vy"] = p_diag[3];
    data["ekf_P_z"] = p_diag[4];
    data["ekf_P_vz"] = p_diag[5];
    data["ekf_P_yaw"] = p_diag[6];
    data["ekf_P_w"] = p_diag[7];
    data["ekf_P_r0"] = p_diag[8];
    data["ekf_P_r1"] = p_diag[9];
    data["ekf_P_r2"] = p_diag[10];
    data["ekf_P_r3"] = p_diag[11];
    data["ekf_P_h1"] = p_diag[12];
    data["ekf_P_h2"] = p_diag[13];
    data["ekf_P_h3"] = p_diag[14];
  }
  if (ekf_obj.P.rows() >= 18 && ekf_obj.P.cols() >= 18) {
    data["ekf_P_ax"] = ekf_obj.P(15, 15);
    data["ekf_P_ay"] = ekf_obj.P(16, 16);
    data["ekf_P_az"] = ekf_obj.P(17, 17);
  } else {
    const Eigen::Vector3d pa = t.imm_accel_var();
    data["ekf_P_ax"] = pa.x();
    data["ekf_P_ay"] = pa.y();
    data["ekf_P_az"] = pa.z();
  }

  const auto dbg = t.track_debug_state();
  data["target_last_id"] = dbg.last_id;
  data["target_armor_num"] = dbg.armor_num;
  data["target_converged"] = dbg.converged ? 1 : 0;
  data["target_update_count"] = dbg.update_count;
  data["target_is_switch"] = dbg.is_switch ? 1 : 0;
  data["target_switch_count"] = dbg.switch_count;
  data["target_jumped"] = t.jumped ? 1 : 0;

  const auto imm = t.imm_diagnostics();
  data["imm_loglik_cv"] = imm.loglik_cv;
  data["imm_loglik_ca"] = imm.loglik_ca;
  data["imm_loglik_diff"] = imm.loglik_diff;
  data["imm_nis_cv"] = imm.nis_cv;
  data["imm_nis_ca"] = imm.nis_ca;
  data["imm_a_norm"] = imm.a_norm;
  data["imm_v_norm"] = imm.v_norm;
  data["imm_dt"] = imm.dt;

  const auto & ekf_data = ekf_obj.data;
  auto copy_ekf = [&](const char * key) {
    if (const auto it = ekf_data.find(key); it != ekf_data.end()) {
      data[key] = it->second;
    }
  };
  copy_ekf("residual_yaw");
  copy_ekf("residual_pitch");
  copy_ekf("residual_distance");
  copy_ekf("residual_angle");
  copy_ekf("nis");
  copy_ekf("nees");
  copy_ekf("nis_fail");
  copy_ekf("nees_fail");
  copy_ekf("recent_nis_failures");

  const auto op = t.outpost_debug_state();
  data["outpost_locked"] = op.locked ? 1 : 0;
  data["outpost_last_obs_id"] = op.last_obs_id;
  data["outpost_last_e_z"] = op.last_e_z;
}

}  // namespace modules
#endif  // AUTO_AIM_WITH_OMNISCOPE

#endif  // MODULES_TRACKER_TELEMETRY_HPP
