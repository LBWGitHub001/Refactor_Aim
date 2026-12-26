#include "methods/tracker/solver/solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "tools/math_tools.hpp"

namespace auto_aim
{
constexpr double LIGHTBAR_LENGTH = 56e-3;     // m
constexpr double BIG_ARMOR_WIDTH = 230e-3;    // m
constexpr double SMALL_ARMOR_WIDTH = 135e-3;  // m

const std::vector<cv::Point3f> BIG_ARMOR_POINTS{
  {0, BIG_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -BIG_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -BIG_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2},
  {0, BIG_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2}};
const std::vector<cv::Point3f> SMALL_ARMOR_POINTS{
  {0, SMALL_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -SMALL_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -SMALL_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2},
  {0, SMALL_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2}};

Solver::Solver(const Calibration & params) : R_gimbal2world_(Eigen::Matrix3d::Identity())
{
  apply_params(params);
}

void Solver::apply_params(const Calibration & params)
{
  R_gimbal2imubody_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(params.R_gimbal2imubody.data());
  R_camera2gimbal_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(params.R_camera2gimbal.data());
  t_camera2gimbal_ = Eigen::Matrix<double, 3, 1>(params.t_camera2gimbal.data());

  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> camera_matrix(params.camera_matrix.data());
  Eigen::Matrix<double, 1, 5> distort_coeffs(params.distort_coeffs.data());
  cv::eigen2cv(camera_matrix, camera_matrix_);
  cv::eigen2cv(distort_coeffs, distort_coeffs_);
}

Eigen::Matrix3d Solver::R_gimbal2world() const { return R_gimbal2world_; }

void Solver::set_R_gimbal2world(const Eigen::Quaterniond & q)
{
  Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
  R_gimbal2world_ = R_gimbal2imubody_.transpose() * R_imubody2imuabs * R_gimbal2imubody_;
}

bool Solver::select_pnp_solution(
  std::vector<cv::Mat> & rvecs, std::vector<cv::Mat> & tvecs, const Armor & armor) const
{
  if (rvecs.empty()) return false;
  // 单个解时无需甄别，直接确认深度为正即可。
  if (rvecs.size() == 1) return tvecs[0].at<double>(2) > 0.0;

  const auto & object_points =
    (armor.type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;

  struct Cand
  {
    std::size_t idx;
    double reproj;  // 平均重投影误差
    double roll;    // 云台系下的 roll 角，单位 rad
    bool depth_ok;  // 所有物体系点是否都在相机前方
  };

  std::vector<Cand> cands;
  cands.reserve(rvecs.size());

  for (std::size_t i = 0; i < rvecs.size(); ++i) {
    // 深度检查：tvec.z 为正只说明板中心在前方，还要确认四个角点都在前方。
    const double tz = tvecs[i].at<double>(2);
    bool depth_ok = tz > 0.0;
    if (depth_ok) {
      cv::Mat rmat;
      cv::Rodrigues(rvecs[i], rmat);
      const double * R = rmat.ptr<double>();
      // 物体系四角点 x 恒为 0，故只需检查 y/z 方向对深度的贡献
      for (const auto & p : object_points) {
        const double z = R[2] * p.x + R[5] * p.y + R[8] * p.z + tz;
        if (z <= 0.0) {
          depth_ok = false;
          break;
        }
      }
    }

    std::vector<cv::Point2f> proj_real;
    cv::projectPoints(
      object_points, rvecs[i], tvecs[i], camera_matrix_, distort_coeffs_, proj_real);
    double err = std::numeric_limits<double>::max();
    if (proj_real.size() == armor.points.size()) {
      err = 0.0;
      for (std::size_t k = 0; k < proj_real.size(); ++k)
        err += cv::norm(proj_real[k] - armor.points[k]);
      err /= static_cast<double>(proj_real.size());
    }

    // roll 角：板绕自身法向的转角，装甲板基本竖直，正常应接近 0
    cv::Mat rmat2;
    cv::Rodrigues(rvecs[i], rmat2);
    Eigen::Matrix3d R_armor2camera;
    cv::cv2eigen(rmat2, R_armor2camera);
    const Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
    const Eigen::Vector3d ypr = tools::eulers(R_armor2gimbal, 2, 1, 0);
    const double roll = std::abs(ypr[2]);

    cands.push_back({i, err, roll, depth_ok});
  }

  // 1. 只保留深度合法的解
  std::vector<Cand> valid;
  for (const auto & c : cands)
    if (c.depth_ok) valid.push_back(c);
  if (valid.empty()) return false;
  if (valid.size() == 1) {
    std::swap(rvecs[0], rvecs[valid[0].idx]);
    std::swap(tvecs[0], tvecs[valid[0].idx]);
    return true;
  }

  // 2. 重投影误差差异显著时直接取小者（差异小于 0.5 px 视为无法区分）
  std::sort(
    valid.begin(), valid.end(), [](const Cand & a, const Cand & b) { return a.reproj < b.reproj; });
  if (valid[0].reproj + 0.5 < valid[1].reproj) {
    std::swap(rvecs[0], rvecs[valid[0].idx]);
    std::swap(tvecs[0], tvecs[valid[0].idx]);
    return true;
  }

  // 3. 重投影误差接近时，用 roll 角判定：装甲板竖直，roll 应接近 0。
  constexpr double kMaxRoll = 10.0 * CV_PI / 180.0;
  std::vector<Cand> upright;
  for (const auto & c : valid)
    if (c.roll < kMaxRoll) upright.push_back(c);

  if (upright.size() == 1) {
    std::swap(rvecs[0], rvecs[upright[0].idx]);
    std::swap(tvecs[0], tvecs[upright[0].idx]);
    return true;
  }

  // 4. 仍有多个合格解：取 roll 最小者。
  const Cand * best = nullptr;
  for (const auto & c : (upright.empty() ? valid : upright))
    if (!best || c.roll < best->roll) best = &c;

  std::swap(rvecs[0], rvecs[best->idx]);
  std::swap(tvecs[0], tvecs[best->idx]);
  return true;
}

bool Solver::solve_pnp(Armor & armor) const
{
  armor.pnp = PnpResult{};
  if (armor.points.size() != 4) return false;

  const auto & object_points =
    (armor.type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;

  // 平面 PnP 对同一组角点恒有两个解。只取单一解会随噪声在两解之间翻转，
  // 因此用 solvePnPGeneric 取全部候选，再由 select_pnp_solution 甄别。
  std::vector<cv::Mat> rvecs, tvecs;
  cv::solvePnPGeneric(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvecs, tvecs, false,
    cv::SOLVEPNP_IPPE);
  if (!select_pnp_solution(rvecs, tvecs, armor)) return false;

  const int n = std::min<int>(static_cast<int>(rvecs.size()), 2);
  for (int i = 0; i < n; ++i) {
    cv::cv2eigen(tvecs[i], armor.pnp.cands[i].t_camera);
    cv::Mat rmat;
    cv::Rodrigues(rvecs[i], rmat);
    cv::cv2eigen(rmat, armor.pnp.cands[i].R_armor2camera);
  }
  armor.pnp.count = n;
  armor.pnp.valid = (n > 0);

  {
    std::vector<cv::Point2f> projected;
    cv::projectPoints(
      object_points, rvecs[0], tvecs[0], camera_matrix_, distort_coeffs_, projected);
    double sum = 0.0;
    double worst = 0.0;
    for (std::size_t i = 0; i < projected.size(); ++i) {
      const double e = cv::norm(projected[i] - armor.points[i]);
      sum += e;
      worst = std::max(worst, e);
    }
    armor.reproj_error = sum / static_cast<double>(projected.size());
    armor.reproj_error_max = worst;
  }

  armor.xyz_in_gimbal = R_camera2gimbal_ * armor.pnp.cands[0].t_camera + t_camera2gimbal_;
  const Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * armor.pnp.cands[0].R_armor2camera;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  return true;
}

bool Solver::refine_pose_ba(Armor & armor) const
{
  if (!armor.pnp.valid || armor.pnp.count <= 0) {
    if (!solve_pnp(armor)) return false;
  }

  const auto & primary = armor.pnp.cands[0];
  armor.xyz_in_gimbal = R_camera2gimbal_ * primary.t_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  const Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * primary.R_armor2camera;
  const Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);
  armor.yaw_raw = armor.ypr_in_world[0];

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  // 平衡不做 BA，因为 pitch=15° 假设不成立
  const bool is_balance = (armor.type == ArmorType::big) &&
                          (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                           armor.name == ArmorName::five);
  if (is_balance) return true;

  optimize_pose_ba(armor);
  return true;
}

void Solver::solve(Armor & armor) const
{
  if (solve_pnp(armor)) {
    refine_pose_ba(armor);
  }
}

std::vector<cv::Point2f> Solver::reproject_armor(
  const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const
{
  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto pitch = (name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0 : 15.0 * CV_PI / 180.0;
  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  cv::Vec3d rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, rvec);
  cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  std::vector<cv::Point2f> image_points;
  const auto & object_points = (type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;
  cv::projectPoints(object_points, rvec, tvec, camera_matrix_, distort_coeffs_, image_points);
  return image_points;
}

double Solver::oupost_reprojection_error(Armor armor, const double & pitch)
{
  const auto & object_points =
    (armor.type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;

  cv::Vec3d rvec, tvec;
  cv::solvePnP(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  auto yaw = armor.ypr_in_world[0];
  auto xyz_in_world = armor.xyz_in_world;

  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d _R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d _R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * _R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  cv::Vec3d _rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(_R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, _rvec);
  cv::Vec3d _tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  std::vector<cv::Point2f> image_points;
  cv::projectPoints(object_points, _rvec, _tvec, camera_matrix_, distort_coeffs_, image_points);

  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  return error;
}

void Solver::optimize_pose_ba(Armor & armor) const
{
  const double yaw_raw = armor.ypr_in_world[0];
  armor.yaw_raw = yaw_raw;

  const double fx = camera_matrix_.at<double>(0, 0);
  const double fy = camera_matrix_.at<double>(1, 1);
  const double cx = camera_matrix_.at<double>(0, 2);
  const double cy = camera_matrix_.at<double>(1, 2);

  // 对检测角点一次性去畸变到理想针孔像素平面，消除边缘镜头畸变偏差
  std::vector<cv::Point2f> undist_pts;
  cv::undistortPoints(
    armor.points, undist_pts, camera_matrix_, distort_coeffs_, cv::noArray(), camera_matrix_);

  Eigen::Vector2d obs[4];
  for (int i = 0; i < 4; ++i) {
    obs[i] = Eigen::Vector2d(undist_pts[i].x, undist_pts[i].y);
  }

  const auto & object_points =
    (armor.type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;
  const double pitch =
    (armor.name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0 : 15.0 * CV_PI / 180.0;
  const double sp = std::sin(pitch);
  const double cp = std::cos(pitch);

  // 预计算绕自身 y 轴倾斜 pitch 后的物体系角点 q_i = R_y(pitch) * p_i
  Eigen::Vector3d q[4];
  for (int i = 0; i < 4; ++i) {
    const double ox = static_cast<double>(object_points[i].x);
    const double oy = static_cast<double>(object_points[i].y);
    const double oz = static_cast<double>(object_points[i].z);
    q[i] = Eigen::Vector3d(cp * ox + sp * oz, oy, -sp * ox + cp * oz);
  }

  const Eigen::Matrix3d R_world2camera = R_camera2gimbal_.transpose() * R_gimbal2world_.transpose();

  // 4-DOF 残差与解析雅可比求值（Huber δ = 3.0 px，避免 4 点对 4 变量时过小阈值触发退化）
  auto eval = [&](
                const Eigen::Vector3d & t, double yaw, double & cost, Eigen::Matrix4d * H_out,
                Eigen::Vector4d * g_out) -> bool {
    constexpr double kHuberDelta = 3.0;
    constexpr double kMinDepth = 1e-3;

    cost = 0.0;
    if (H_out) H_out->setZero();
    if (g_out) g_out->setZero();

    const double cos_y = std::cos(yaw);
    const double sin_y = std::sin(yaw);

    for (int i = 0; i < 4; ++i) {
      const Eigen::Vector3d p_w(
        cos_y * q[i].x() - sin_y * q[i].y(), sin_y * q[i].x() + cos_y * q[i].y(), q[i].z());
      const Eigen::Vector3d p_c = R_world2camera * p_w + t;
      if (p_c.z() <= kMinDepth) return false;

      const double inv_z = 1.0 / p_c.z();
      const double inv_z2 = inv_z * inv_z;
      const Eigen::Vector2d u_pred(fx * p_c.x() * inv_z + cx, fy * p_c.y() * inv_z + cy);
      const Eigen::Vector2d r = u_pred - obs[i];
      const double err2 = r.squaredNorm();
      const double err = std::sqrt(err2);

      double rho = err2;
      double w = 1.0;
      if (err > kHuberDelta) {
        rho = 2.0 * kHuberDelta * err - kHuberDelta * kHuberDelta;
        w = kHuberDelta / err;
      }
      cost += rho;

      if (H_out && g_out) {
        const Eigen::Vector3d dp_c_dyaw = R_world2camera * Eigen::Vector3d(-p_w.y(), p_w.x(), 0.0);
        Eigen::Matrix<double, 2, 3> J_pi;
        J_pi << fx * inv_z, 0.0, -fx * p_c.x() * inv_z2, 0.0, fy * inv_z, -fy * p_c.y() * inv_z2;

        Eigen::Matrix<double, 2, 4> J;
        J.leftCols<3>() = J_pi;
        J.col(3) = J_pi * dp_c_dyaw;

        *H_out += w * (J.transpose() * J);
        *g_out += w * (J.transpose() * r);
      }
    }
    return true;
  };

  // 单起点 Levenberg-Marquardt（Marquardt 对角缩放阻尼，平衡平移与角度尺度差）
  auto run_lm = [&](
                  Eigen::Vector3d t, double yaw, Eigen::Vector3d & t_out, double & yaw_out,
                  double & cost_out) -> bool {
    constexpr int kMaxIter = 20;
    double lambda = 1e-2;
    double cost = 0.0;
    Eigen::Matrix4d H = Eigen::Matrix4d::Zero();
    Eigen::Vector4d g = Eigen::Vector4d::Zero();

    if (!eval(t, yaw, cost, &H, &g)) return false;

    for (int iter = 0; iter < kMaxIter; ++iter) {
      Eigen::Matrix4d H_damped = H;
      for (int d = 0; d < 4; ++d) {
        H_damped(d, d) += lambda * std::max(H(d, d), 1e-6);
      }

      Eigen::LDLT<Eigen::Matrix4d> ldlt(H_damped);
      if (ldlt.info() != Eigen::Success) {
        lambda = std::min(lambda * 5.0, 1e7);
        if (lambda >= 1e7) break;
        continue;
      }

      const Eigen::Vector4d dx = ldlt.solve(-g);

      if (dx.head<3>().norm() < 1e-5 && std::abs(dx[3]) < 1e-6) break;

      if (dx.head<3>().norm() > 2.0 || std::abs(dx[3]) > 0.5 * CV_PI) {
        lambda = std::min(lambda * 5.0, 1e7);
        if (lambda >= 1e7) break;
        continue;
      }

      const Eigen::Vector3d t_try = t + dx.head<3>();
      const double yaw_try = tools::limit_rad(yaw + dx[3]);
      double cost_try = 0.0;
      Eigen::Matrix4d H_try = Eigen::Matrix4d::Zero();
      Eigen::Vector4d g_try = Eigen::Vector4d::Zero();

      if (eval(t_try, yaw_try, cost_try, &H_try, &g_try) && cost_try < cost) {
        const double improvement = cost - cost_try;
        t = t_try;
        yaw = yaw_try;
        cost = cost_try;
        H = H_try;
        g = g_try;
        lambda = std::max(lambda / 3.0, 1e-7);
        if (
          improvement < 1e-10 * (1.0 + cost) && dx.head<3>().norm() < 1e-4 &&
          std::abs(dx[3]) < 1e-5) {
          break;
        }
      } else {
        lambda = std::min(lambda * 5.0, 1e7);
        if (lambda >= 1e7) break;
      }
    }

    t_out = t;
    yaw_out = tools::limit_rad(yaw);
    cost_out = cost;
    return true;
  };

  struct Seed
  {
    Eigen::Vector3d t;
    double yaw;
  };

  const Eigen::Vector3d t0 = armor.pnp.cands[0].t_camera;

  std::vector<Seed> seeds;
  seeds.reserve(4);
  seeds.push_back({t0, yaw_raw});
  seeds.push_back({t0, tools::limit_rad(2.0 * armor.ypd_in_world[0] - yaw_raw)});
  if (std::abs(tools::limit_rad(yaw_raw - armor.ypd_in_world[0])) > 80.0 * CV_PI / 180.0) {
    seeds.push_back({t0, armor.ypd_in_world[0]});
  }

  if (armor.pnp.count >= 2) {
    const Eigen::Vector3d & t1 = armor.pnp.cands[1].t_camera;
    if (t1.z() > 0.1) {
      const Eigen::Matrix3d R_a2w_1 =
        R_gimbal2world_ * R_camera2gimbal_ * armor.pnp.cands[1].R_armor2camera;
      const double yaw1 = tools::eulers(R_a2w_1, 2, 1, 0)[0];
      seeds.push_back({t1, yaw1});
    }
  }

  double baseline_cost = std::numeric_limits<double>::infinity();
  const bool baseline_ok = eval(t0, yaw_raw, baseline_cost, nullptr, nullptr);

  constexpr double kMaxFrontAngle = 85.0 * CV_PI / 180.0;
  constexpr double kMinDistZ = 0.1;
  constexpr double kMaxDistZ = 30.0;

  bool has_best = false;
  Eigen::Vector3d best_t = t0;
  double best_yaw = yaw_raw;
  double best_cost = std::numeric_limits<double>::infinity();

  for (const auto & seed : seeds) {
    Eigen::Vector3d t_opt = seed.t;
    double yaw_opt = seed.yaw;
    double cost_opt = 0.0;
    if (!run_lm(seed.t, seed.yaw, t_opt, yaw_opt, cost_opt)) continue;
    if (t_opt.z() <= kMinDistZ || t_opt.z() >= kMaxDistZ) continue;
    if ((t_opt - seed.t).norm() >= std::max(0.5, 0.35 * seed.t.z())) continue;

    const Eigen::Vector3d xyz_g = R_camera2gimbal_ * t_opt + t_camera2gimbal_;
    const Eigen::Vector3d xyz_w = R_gimbal2world_ * xyz_g;
    const double los_yaw = std::atan2(xyz_w.y(), xyz_w.x());
    if (std::abs(tools::limit_rad(yaw_opt - los_yaw)) >= kMaxFrontAngle) continue;

    if (baseline_ok && cost_opt > baseline_cost + 1e-9) continue;

    if (!has_best || cost_opt < best_cost) {
      has_best = true;
      best_t = t_opt;
      best_yaw = yaw_opt;
      best_cost = cost_opt;
    }
  }

  if (!has_best) return;

  // 同步回写 Armor 位置、球坐标、世界/云台系欧拉角及带畸变重投影误差
  armor.xyz_in_gimbal = R_camera2gimbal_ * best_t + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  const double cos_yaw = std::cos(best_yaw);
  const double sin_yaw = std::sin(best_yaw);
  // clang-format off
  const Eigen::Matrix3d R_armor2world_opt {
    {cos_yaw * cp, -sin_yaw, cos_yaw * sp},
    {sin_yaw * cp,  cos_yaw, sin_yaw * sp},
    {         -sp,        0,           cp}
  };
  // clang-format on
  const Eigen::Matrix3d R_armor2gimbal_opt = R_gimbal2world_.transpose() * R_armor2world_opt;
  armor.ypr_in_world = Eigen::Vector3d(best_yaw, pitch, 0.0);
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal_opt, 2, 1, 0);

  const Eigen::Matrix3d R_armor2camera_opt = R_world2camera * R_armor2world_opt;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera_opt, R_armor2camera_cv);
  cv::Vec3d rvec_opt;
  cv::Rodrigues(R_armor2camera_cv, rvec_opt);
  const cv::Vec3d tvec_opt(best_t.x(), best_t.y(), best_t.z());

  std::vector<cv::Point2f> projected;
  cv::projectPoints(object_points, rvec_opt, tvec_opt, camera_matrix_, distort_coeffs_, projected);
  double sum = 0.0;
  double worst = 0.0;
  for (std::size_t i = 0; i < projected.size(); ++i) {
    const double e = cv::norm(projected[i] - armor.points[i]);
    sum += e;
    worst = std::max(worst, e);
  }
  armor.reproj_error = sum / static_cast<double>(projected.size());
  armor.reproj_error_max = worst;
}

std::vector<cv::Point2f> Solver::world2pixel(const std::vector<cv::Point3f> & worldPoints)
{
  Eigen::Matrix3d R_world2camera = R_camera2gimbal_.transpose() * R_gimbal2world_.transpose();
  Eigen::Vector3d t_world2camera = -R_camera2gimbal_.transpose() * t_camera2gimbal_;

  cv::Mat rvec;
  cv::Mat tvec;
  cv::eigen2cv(R_world2camera, rvec);
  cv::eigen2cv(t_world2camera, tvec);

  std::vector<cv::Point3f> valid_world_points;
  for (const auto & world_point : worldPoints) {
    Eigen::Vector3d world_point_eigen(world_point.x, world_point.y, world_point.z);
    Eigen::Vector3d camera_point = R_world2camera * world_point_eigen + t_world2camera;

    if (camera_point.z() > 0) {
      valid_world_points.push_back(world_point);
    }
  }
  if (valid_world_points.empty()) {
    return std::vector<cv::Point2f>();
  }
  std::vector<cv::Point2f> pixelPoints;
  cv::projectPoints(valid_world_points, rvec, tvec, camera_matrix_, distort_coeffs_, pixelPoints);
  return pixelPoints;
}
}  // namespace auto_aim
