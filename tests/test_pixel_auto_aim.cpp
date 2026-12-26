#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <iostream>
#include <list>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/eigen.hpp>
#include <random>
#include <string>
#include <vector>

#include "apps/auto_aim_pixel/application.hpp"
#include "methods/pixel_auto_aim/camera_model.hpp"
#include "methods/pixel_auto_aim/frontend.hpp"
#include "methods/pixel_auto_aim/multi_tracker.hpp"
#include "methods/pixel_auto_aim/robot_model.hpp"
#include "tools/math_tools.hpp"

namespace
{

#ifndef AUTO_AIM_SOURCE_DIR
#define AUTO_AIM_SOURCE_DIR "."
#endif

auto_aim::Calibration make_test_calibration()
{
  auto_aim::Calibration c;
  c.R_gimbal2imubody = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  c.camera_matrix = {
    1818.2616078589235, 0.0, 703.8607727723271,
    0.0, 1816.5751262244844, 570.2397898080102,
    0.0, 0.0, 1.0};
  c.distort_coeffs = {
    -0.08283172203391537, 0.1751866754713143, -0.0003758661939308277, 3.2330374061035256e-05, 0.0};
  c.R_camera2gimbal = {0, 0, 1, -1, 0, 0, 0, -1, 0};
  c.t_camera2gimbal = {0.18089617453251859, 0.0038468007459533785, 0.094139945222010288};
  return c;
}

cv::Mat make_cv_K(const auto_aim::Calibration & c)
{
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> K(c.camera_matrix.data());
  cv::Mat out;
  cv::eigen2cv(K, out);
  return out;
}

cv::Mat make_cv_D(const auto_aim::Calibration & c)
{
  cv::Mat out(1, static_cast<int>(c.distort_coeffs.size()), CV_64F);
  for (std::size_t i = 0; i < c.distort_coeffs.size(); ++i) {
    out.at<double>(0, static_cast<int>(i)) = c.distort_coeffs[i];
  }
  return out;
}

std::list<auto_aim::Armor> project_truth_armors(
  const pixel_auto_aim::PixelRobotModel & truth_model,
  const pixel_auto_aim::PixelCameraModel & cam,
  const cv::Mat & K, const cv::Mat & D,
  double pixel_noise_std, std::mt19937 & rng, int img_w, int img_h)
{
  std::normal_distribution<double> noise(0.0, pixel_noise_std);
  std::list<auto_aim::Armor> out;

  const auto & x = truth_model.x_vec();
  const int n = truth_model.armor_num();
  const double beta = pixel_auto_aim::kNormalArmorPitchRad;
  const double c_beta = std::cos(beta);
  const double s_beta = std::sin(beta);
  const Eigen::Vector3d cam_pos = cam.camera_position_world();

  cv::Mat R_w2c_cv;
  cv::eigen2cv(cam.R_world2camera(), R_w2c_cv);
  cv::Vec3d rvec;
  cv::Rodrigues(R_w2c_cv, rvec);
  const Eigen::Vector3d t_w2c = -cam.R_world2camera() * cam_pos;
  const cv::Vec3d tvec(t_w2c.x(), t_w2c.y(), t_w2c.z());

  for (int i = 0; i < n; ++i) {
    const double phi = tools::limit_rad(x[pixel_auto_aim::PixelRobotModel::S_YAW] + i * 2.0 * M_PI / n);
    const double r_i = (n == 4 && i % 2 == 1) ? x[pixel_auto_aim::PixelRobotModel::S_RL]
                                              : x[pixel_auto_aim::PixelRobotModel::S_RF];
    const double h_i = (n == 4 && i % 2 == 1) ? x[pixel_auto_aim::PixelRobotModel::S_HL] : 0.0;
    const Eigen::Vector3d p_a(
      x[pixel_auto_aim::PixelRobotModel::S_X] - r_i * std::cos(phi),
      x[pixel_auto_aim::PixelRobotModel::S_Y] - r_i * std::sin(phi),
      x[pixel_auto_aim::PixelRobotModel::S_Z] + h_i);
    const Eigen::Vector3d outward(-std::cos(phi) * c_beta, -std::sin(phi) * c_beta, s_beta);
    const Eigen::Vector3d to_cam = (cam_pos - p_a).normalized();
    if (outward.dot(to_cam) < std::cos(72.0 * M_PI / 180.0)) continue;

    const auto [lu, ll] = truth_model.lightbar_endpoints_world(2 * i);
    const auto [ru, rl] = truth_model.lightbar_endpoints_world(2 * i + 1);
    std::vector<cv::Point3f> obj{
      {static_cast<float>(lu.x()), static_cast<float>(lu.y()), static_cast<float>(lu.z())},
      {static_cast<float>(ru.x()), static_cast<float>(ru.y()), static_cast<float>(ru.z())},
      {static_cast<float>(rl.x()), static_cast<float>(rl.y()), static_cast<float>(rl.z())},
      {static_cast<float>(ll.x()), static_cast<float>(ll.y()), static_cast<float>(ll.z())}};

    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, rvec, tvec, K, D, proj);

    bool in_img = true;
    for (auto & p : proj) {
      p.x += static_cast<float>(noise(rng));
      p.y += static_cast<float>(noise(rng));
      if (p.x < 25.0f || p.x > img_w - 25.0f || p.y < 25.0f || p.y > img_h - 25.0f) {
        in_img = false;
        break;
      }
    }
    if (!in_img) continue;

    auto_aim::Armor armor(
      auto_aim::Color::blue, auto_aim::ArmorName::three, 0.95f, cv::Rect(0, 0, 10, 10), proj);
    armor.type = auto_aim::ArmorType::small;
    armor.priority = auto_aim::ArmorPriority::second;
    out.push_back(std::move(armor));
  }

  return out;
}

bool test_jacobian()
{
  const auto calib = make_test_calibration();
  pixel_auto_aim::PixelCameraModel cam(calib);
  const Eigen::Quaterniond q =
    Eigen::AngleAxisd(0.18, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(-0.07, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(0.03, Eigen::Vector3d::UnitX());
  cam.set_imu_quaternion(q);

  pixel_auto_aim::PixelRobotConfig cfg;
  pixel_auto_aim::PixelRobotModel model(
    auto_aim::ArmorName::three, auto_aim::ArmorType::small, auto_aim::ArmorPriority::second, cfg);

  Eigen::Matrix<double, 11, 1> x;
  x << 3.4, 0.65, -0.15, 0.5, -0.3, 0.1, 0.42, 2.8, 0.22, 0.27, 0.04;
  Eigen::Matrix<double, 11, 11> P = Eigen::Matrix<double, 11, 11>::Identity();
  model.set_state_for_test(x, P, cam);

  constexpr double eps = 1e-6;
  double max_err = 0.0;

  for (int bar_id = 0; bar_id < 8; ++bar_id) {
    const auto H_ana = model.observation_jacobian(bar_id, cam);
    Eigen::Matrix<double, 4, 11> H_num = Eigen::Matrix<double, 4, 11>::Zero();

    for (int col = 0; col < 11; ++col) {
      Eigen::Matrix<double, 11, 1> xp = x;
      Eigen::Matrix<double, 11, 1> xm = x;
      xp[col] += eps;
      xm[col] -= eps;

      model.set_state_for_test(xp, P, cam);
      const auto [pu_p, pl_p] = model.lightbar_endpoints_world(bar_id);
      const auto uvp_u = cam.project_world_point(pu_p);
      const auto uvp_l = cam.project_world_point(pl_p);

      model.set_state_for_test(xm, P, cam);
      const auto [pu_m, pl_m] = model.lightbar_endpoints_world(bar_id);
      const auto uvm_u = cam.project_world_point(pu_m);
      const auto uvm_l = cam.project_world_point(pl_m);

      if (!uvp_u.valid || !uvp_l.valid || !uvm_u.valid || !uvm_l.valid) {
        std::cerr << "[Test 1] Invalid projection for bar " << bar_id << " col " << col << "\n";
        return false;
      }

      H_num(0, col) = (uvp_u.uv.x() - uvm_u.uv.x()) / (2.0 * eps);
      H_num(1, col) = (uvp_u.uv.y() - uvm_u.uv.y()) / (2.0 * eps);
      H_num(2, col) = (uvp_l.uv.x() - uvm_l.uv.x()) / (2.0 * eps);
      H_num(3, col) = (uvp_l.uv.y() - uvm_l.uv.y()) / (2.0 * eps);
    }

    const double err = (H_ana - H_num).cwiseAbs().maxCoeff();
    max_err = std::max(max_err, err);
    model.set_state_for_test(x, P, cam);
  }

  std::cout << "[Test 1] Jacobian max abs error = " << max_err << "\n";
  if (max_err >= 1e-4) {
    std::cerr << "[Test 1] FAIL: error >= 1e-4\n";
    return false;
  }
  return true;
}

bool test_end_to_end_tracking()
{
  const auto calib = make_test_calibration();
  const cv::Mat K = make_cv_K(calib);
  const cv::Mat D = make_cv_D(calib);
  constexpr int img_w = 1440;
  constexpr int img_h = 1080;
  const cv::Mat dummy_img(img_h, img_w, CV_8UC3, cv::Scalar::all(0));

  pixel_auto_aim::PixelCameraModel truth_cam(calib);
  pixel_auto_aim::PixelCameraModel est_cam(calib);

  pixel_auto_aim::PixelFrontendConfig fe_cfg;
  fe_cfg.image_margin = 20.0;
  pixel_auto_aim::PixelFrontend frontend(fe_cfg);

  pixel_auto_aim::PixelTrackerConfig trk_cfg;
  trk_cfg.enemy_color = auto_aim::Color::blue;
  pixel_auto_aim::PixelMultiTracker tracker(trk_cfg);

  Eigen::Matrix<double, 11, 1> x_true;
  x_true << 2.9, 0.15, -0.05, 0.6, -0.4, 0.0, 0.1, 3.5, 0.22, 0.27, 0.04;
  pixel_auto_aim::PixelRobotModel truth_model(
    auto_aim::ArmorName::three, auto_aim::ArmorType::small, auto_aim::ArmorPriority::second,
    trk_cfg.robot);

  std::mt19937 rng(20261226);
  const auto t0 = std::chrono::steady_clock::now();
  constexpr double dt = 0.01;
  constexpr int total_frames = 120;

  pixel_auto_aim::StepResult last_res;
  for (int f = 0; f < total_frames; ++f) {
    const double t_sec = f * dt;
    const auto stamp = t0 + std::chrono::milliseconds(f * 10);

    // 云台缓慢摆动
    const double g_yaw = 0.08 * std::sin(0.8 * t_sec);
    const double g_pitch = 0.03 * std::sin(0.5 * t_sec);
    const Eigen::Quaterniond q =
      Eigen::AngleAxisd(g_yaw, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(g_pitch, Eigen::Vector3d::UnitY());
    truth_cam.set_imu_quaternion(q);
    est_cam.set_imu_quaternion(q);

    truth_model.set_state_for_test(x_true, Eigen::Matrix<double, 11, 11>::Identity(), truth_cam);
    const auto raw_armors =
      project_truth_armors(truth_model, truth_cam, K, D, 0.8, rng, img_w, img_h);
    const auto fe_out = frontend.process(dummy_img, raw_armors, est_cam);
    last_res = tracker.step(fe_out.armors, fe_out.extra_lightbars, stamp, est_cam, false);

    // 推进真值
    x_true[0] += x_true[3] * dt;
    x_true[1] += x_true[4] * dt;
    x_true[2] += x_true[5] * dt;
    x_true[6] = tools::limit_rad(x_true[6] + x_true[7] * dt);
  }

  // 退回一帧对齐到最后一帧观测时刻的真值
  x_true[0] -= x_true[3] * dt;
  x_true[1] -= x_true[4] * dt;
  x_true[2] -= x_true[5] * dt;
  x_true[6] = tools::limit_rad(x_true[6] - x_true[7] * dt);

  if (!last_res.target.has_value()) {
    std::cerr << "[Test 2] FAIL: target not converged after " << total_frames << " frames\n";
    return false;
  }

  const auto * mdl = tracker.model(auto_aim::ArmorName::three);
  if (!mdl) {
    std::cerr << "[Test 2] FAIL: model missing\n";
    return false;
  }
  const auto est = mdl->state();
  const double pos_err =
    Eigen::Vector3d(est.x - x_true[0], est.y - x_true[1], est.z - x_true[2]).norm();
  const double vel_err = Eigen::Vector2d(est.vx - x_true[3], est.vy - x_true[4]).norm();
  const double omega_err = std::abs(est.omega - x_true[7]);
  const double rf_err = std::abs(est.radius_forward - x_true[8]);
  const double rl_err = std::abs(est.radius_lateral - x_true[9]);
  const double r_err = std::max(rf_err, rl_err);

  // TrackState 导出与 state_at(0.1) 校验
  const auto ts = *last_res.target;
  const auto armor_list = ts.armor_xyza_list();
  if (armor_list.size() != 4) {
    std::cerr << "[Test 2] FAIL: armor_xyza_list size = " << armor_list.size() << "\n";
    return false;
  }
  const Eigen::VectorXd pred_01 = ts.state_at(0.1);
  const double expected_x_01 = est.x + est.vx * 0.1;
  const double expected_y_01 = est.y + est.vy * 0.1;
  const double expected_yaw_01 = tools::limit_rad(est.yaw + est.omega * 0.1);
  const double pred_pos_diff =
    Eigen::Vector2d(pred_01[0] - expected_x_01, pred_01[2] - expected_y_01).norm();
  const double pred_yaw_diff = std::abs(tools::limit_rad(pred_01[6] - expected_yaw_01));

  std::cout << "[Test 2] pos_err=" << pos_err << "m, vel_err=" << vel_err
            << "m/s, omega_err=" << omega_err << "rad/s, rf_err=" << rf_err
            << "m, rl_err=" << rl_err << "m, hl_est=" << est.height_lateral
            << "m, pred_pos_diff=" << pred_pos_diff << ", pred_yaw_diff=" << pred_yaw_diff << "\n";

  if (
    pos_err >= 0.06 || vel_err >= 0.35 || omega_err >= 0.5 || r_err >= 0.04 ||
    pred_pos_diff >= 1e-4 || pred_yaw_diff >= 1e-4) {
    std::cerr << "[Test 2] FAIL: convergence or TrackState export threshold exceeded\n";
    return false;
  }
  return true;
}

bool test_outlier_nis_gate()
{
  const auto calib = make_test_calibration();
  pixel_auto_aim::PixelCameraModel cam(calib);
  cam.set_imu_quaternion(Eigen::Quaterniond::Identity());

  pixel_auto_aim::PixelRobotConfig cfg;
  pixel_auto_aim::PixelRobotModel model(
    auto_aim::ArmorName::three, auto_aim::ArmorType::small, auto_aim::ArmorPriority::second, cfg);

  Eigen::Matrix<double, 11, 1> x;
  // yaw = -0.55 rad 时，armor 0 (-31.5°) 与 armor 1 (+58.5°) 均在相机可见范围内，
  // 确保右侧偏移 150px 的伪造灯条落入可见灯条槽位并真正触发 NIS 卡方门控。
  x << 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.55, 2.0, 0.22, 0.25, 0.0;
  // 使用收敛态量级协方差（位置 std ≈ 2cm，角度 std ≈ 1.8°，半径 std ≈ 1cm）
  Eigen::Matrix<double, 11, 11> P = Eigen::Matrix<double, 11, 11>::Zero();
  P.diagonal() << 4e-4, 4e-4, 4e-4, 0.04, 0.04, 0.04, 1e-3, 0.04, 1e-4, 1e-4, 1e-4;
  model.set_state_for_test(x, P, cam);

  // 构造一帧正常锚板（armor 0） + 一根偏移 150px 的伪造离群灯条
  const auto [lu, ll] = model.lightbar_endpoints_world(0);
  const auto [ru, rl] = model.lightbar_endpoints_world(1);
  const auto p_lu = cam.project_world_point(lu);
  const auto p_ru = cam.project_world_point(ru);
  const auto p_rl = cam.project_world_point(rl);
  const auto p_ll = cam.project_world_point(ll);

  pixel_auto_aim::PixelArmor2d anchor;
  anchor.color = auto_aim::Color::blue;
  anchor.name = auto_aim::ArmorName::three;
  anchor.type = auto_aim::ArmorType::small;
  anchor.priority = auto_aim::ArmorPriority::second;
  anchor.undist_points = {p_lu.uv, p_ru.uv, p_rl.uv, p_ll.uv};
  anchor.raw_points = anchor.undist_points;

  pixel_auto_aim::PixelLightbar2d outlier;
  outlier.color = auto_aim::Color::blue;
  outlier.name = auto_aim::ArmorName::three;
  outlier.armor_type = auto_aim::ArmorType::small;
  outlier.upper = p_ru.uv + Eigen::Vector2d(150.0, 150.0);
  outlier.lower = p_rl.uv + Eigen::Vector2d(150.0, 150.0);

  const Eigen::Vector3d center_before(x[0], x[1], x[2]);
  model.correct({anchor}, {outlier}, cam);
  const auto & x_after = model.x_vec();
  const double drift = (Eigen::Vector3d(x_after[0], x_after[1], x_after[2]) - center_before).norm();
  const int rejected = model.debug().rejected_lightbars;

  std::cout << "[Test 3] drift=" << drift << "m, rejected_lightbars=" << rejected
            << ", diverged=" << model.diverged() << "\n";
  if (model.diverged() || drift >= 0.03 || rejected < 1) {
    std::cerr << "[Test 3] FAIL: NIS gate did not properly reject outlier\n";
    return false;
  }
  return true;
}

bool test_tact_assembly()
{
  const std::string cfg_path = std::string(AUTO_AIM_SOURCE_DIR) + "/configs/auto_aim_pixel.yaml";
  auto_aim_pixel::Application app(cfg_path);
  app.init();
  const std::string json = app.struct_for_view();

  const bool has_det = json.find("PixelArmorDetector") != std::string::npos;
  const bool has_trk = json.find("PixelArmorTracker") != std::string::npos;
  const bool has_obs = json.find("PixelArmorObservations") != std::string::npos;
  const bool has_tgt = json.find("TrackedTarget") != std::string::npos;

  std::cout << "[Test 4] json_size=" << json.size()
            << " det=" << has_det << " trk=" << has_trk
            << " obs=" << has_obs << " tgt=" << has_tgt << "\n";
  if (json.empty() || !has_det || !has_trk || !has_obs || !has_tgt) {
    std::cerr << "[Test 4] FAIL: missing expected components or topics in struct_for_view JSON\n";
    return false;
  }
  return true;
}

}  // namespace

int main()
{
  int fails = 0;
  if (!test_jacobian()) ++fails;
  if (!test_end_to_end_tracking()) ++fails;
  if (!test_outlier_nis_gate()) ++fails;
  if (!test_tact_assembly()) ++fails;

  if (fails == 0) {
    std::cout << "ALL 4 TESTS PASSED\n";
    return 0;
  }
  std::cerr << fails << " TEST(S) FAILED\n";
  return 1;
}
