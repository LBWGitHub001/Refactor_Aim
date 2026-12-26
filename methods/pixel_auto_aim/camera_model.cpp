#include "methods/pixel_auto_aim/camera_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <stdexcept>

#include "tools/math_tools.hpp"

namespace pixel_auto_aim
{
namespace
{
std::vector<cv::Point3f> armor_object_points(auto_aim::ArmorType type)
{
  const double w = (type == auto_aim::ArmorType::big) ? kBigArmorWidth : kSmallArmorWidth;
  const double hw = 0.5 * w;
  const double hl = 0.5 * kLightbarLength;
  return {
    {0.0f, static_cast<float>(hw), static_cast<float>(hl)},
    {0.0f, static_cast<float>(-hw), static_cast<float>(hl)},
    {0.0f, static_cast<float>(-hw), static_cast<float>(-hl)},
    {0.0f, static_cast<float>(hw), static_cast<float>(-hl)}};
}
}  // namespace

PixelCameraModel::PixelCameraModel(const auto_aim::Calibration & calib)
{
  apply_calibration(calib);
}

void PixelCameraModel::apply_calibration(const auto_aim::Calibration & calib)
{
  if (
    calib.R_gimbal2imubody.size() != 9 || calib.R_camera2gimbal.size() != 9 ||
    calib.t_camera2gimbal.size() != 3 || calib.camera_matrix.size() != 9 ||
    calib.distort_coeffs.size() < 5) {
    throw std::runtime_error("PixelCameraModel: 标定参数向量长度无效");
  }

  R_g2i_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(calib.R_gimbal2imubody.data());
  R_c2g_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(calib.R_camera2gimbal.data());
  t_c2g_ = Eigen::Vector3d(
    calib.t_camera2gimbal[0], calib.t_camera2gimbal[1], calib.t_camera2gimbal[2]);

  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> K(calib.camera_matrix.data());
  fx_ = K(0, 0);
  fy_ = K(1, 1);
  cx_ = K(0, 2);
  cy_ = K(1, 2);

  cv::eigen2cv(K, camera_matrix_);
  const int nd = static_cast<int>(calib.distort_coeffs.size());
  distort_coeffs_ = cv::Mat(1, nd, CV_64F);
  for (int i = 0; i < nd; ++i) {
    distort_coeffs_.at<double>(0, i) = calib.distort_coeffs[static_cast<std::size_t>(i)];
  }

  calibrated_ = true;
  R_c2w_ = R_g2w_ * R_c2g_;
  R_w2c_ = R_c2w_.transpose();
  t_c_in_w_ = R_g2w_ * t_c2g_;
}

void PixelCameraModel::set_imu_quaternion(const Eigen::Quaterniond & q_imu)
{
  const Eigen::Matrix3d R_imubody2imuabs = q_imu.normalized().toRotationMatrix();
  R_g2w_ = R_g2i_.transpose() * R_imubody2imuabs * R_g2i_;
  R_c2w_ = R_g2w_ * R_c2g_;
  R_w2c_ = R_c2w_.transpose();
  t_c_in_w_ = R_g2w_ * t_c2g_;
}

Eigen::Vector2d PixelCameraModel::undistort_point(const cv::Point2f & pt) const
{
  if (!calibrated_) {
    return {pt.x, pt.y};
  }
  const std::vector<cv::Point2f> src{pt};
  std::vector<cv::Point2f> dst;
  cv::undistortPoints(src, dst, camera_matrix_, distort_coeffs_, cv::noArray(), camera_matrix_);
  return {static_cast<double>(dst[0].x), static_cast<double>(dst[0].y)};
}

std::vector<Eigen::Vector2d> PixelCameraModel::undistort_points(
  const std::vector<cv::Point2f> & pts) const
{
  std::vector<Eigen::Vector2d> out;
  out.reserve(pts.size());
  if (pts.empty()) return out;
  if (!calibrated_) {
    for (const auto & p : pts) {
      out.emplace_back(static_cast<double>(p.x), static_cast<double>(p.y));
    }
    return out;
  }

  std::vector<cv::Point2f> dst;
  cv::undistortPoints(pts, dst, camera_matrix_, distort_coeffs_, cv::noArray(), camera_matrix_);
  for (const auto & p : dst) {
    out.emplace_back(static_cast<double>(p.x), static_cast<double>(p.y));
  }
  return out;
}

ProjectedPoint PixelCameraModel::project_world_point(const Eigen::Vector3d & p_world) const
{
  ProjectedPoint res;
  res.p_cam = R_w2c_ * (p_world - t_c_in_w_);
  if (!res.p_cam.allFinite() || res.p_cam.z() <= 0.1) {
    res.valid = false;
    return res;
  }
  const double inv_z = 1.0 / res.p_cam.z();
  res.uv = {fx_ * res.p_cam.x() * inv_z + cx_, fy_ * res.p_cam.y() * inv_z + cy_};
  res.valid = res.uv.allFinite();
  return res;
}

Eigen::Matrix<double, 2, 3> PixelCameraModel::project_jacobian(const Eigen::Vector3d & p_cam) const
{
  Eigen::Matrix<double, 2, 3> J;
  const double z = std::max(p_cam.z(), 1e-6);
  const double inv_z = 1.0 / z;
  const double inv_z2 = inv_z * inv_z;
  J << fx_ * inv_z, 0.0, -fx_ * p_cam.x() * inv_z2,
       0.0, fy_ * inv_z, -fy_ * p_cam.y() * inv_z2;
  return J;
}

InitialArmorPose PixelCameraModel::solve_initial_pnp(const PixelArmor2d & armor) const
{
  InitialArmorPose out;
  if (!calibrated_) return out;

  const auto object_points = armor_object_points(armor.type);
  std::vector<cv::Point2f> img_points;
  img_points.reserve(4);
  for (int i = 0; i < 4; ++i) {
    img_points.emplace_back(
      static_cast<float>(armor.raw_points[static_cast<std::size_t>(i)].x()),
      static_cast<float>(armor.raw_points[static_cast<std::size_t>(i)].y()));
  }

  std::vector<cv::Mat> rvecs, tvecs;
  if (!cv::solvePnPGeneric(
        object_points, img_points, camera_matrix_, distort_coeffs_, rvecs, tvecs, false,
        cv::SOLVEPNP_IPPE) ||
      rvecs.empty()) {
    return out;
  }

  struct Cand
  {
    std::size_t idx = 0;
    double reproj = std::numeric_limits<double>::max();
    double roll = std::numeric_limits<double>::max();
    bool depth_ok = false;
  };

  std::vector<Cand> valid;
  valid.reserve(rvecs.size());

  for (std::size_t i = 0; i < rvecs.size(); ++i) {
    const double tz = tvecs[i].at<double>(2);
    bool depth_ok = tz > 0.0;
    cv::Mat rmat;
    cv::Rodrigues(rvecs[i], rmat);
    if (depth_ok) {
      const double * R = rmat.ptr<double>();
      for (const auto & p : object_points) {
        const double z = R[2] * p.x + R[5] * p.y + R[8] * p.z + tz;
        if (z <= 0.0) {
          depth_ok = false;
          break;
        }
      }
    }
    if (!depth_ok) continue;

    std::vector<cv::Point2f> proj;
    cv::projectPoints(object_points, rvecs[i], tvecs[i], camera_matrix_, distort_coeffs_, proj);
    double err = 0.0;
    for (std::size_t k = 0; k < proj.size(); ++k) {
      err += cv::norm(proj[k] - img_points[k]);
    }
    err /= static_cast<double>(proj.size());

    Eigen::Matrix3d R_a2c;
    cv::cv2eigen(rmat, R_a2c);
    const Eigen::Matrix3d R_a2g = R_c2g_ * R_a2c;
    const double roll = std::abs(tools::eulers(R_a2g, 2, 1, 0)[2]);

    valid.push_back({i, err, roll, true});
  }

  if (valid.empty()) return out;

  std::size_t chosen = valid[0].idx;
  if (valid.size() > 1) {
    std::sort(
      valid.begin(), valid.end(), [](const Cand & a, const Cand & b) { return a.reproj < b.reproj; });
    if (valid[0].reproj + 0.5 < valid[1].reproj) {
      chosen = valid[0].idx;
    } else {
      constexpr double kMaxRoll = 10.0 * M_PI / 180.0;
      const Cand * best = nullptr;
      for (const auto & c : valid) {
        if (c.roll < kMaxRoll && (!best || c.roll < best->roll)) {
          best = &c;
        }
      }
      if (!best) {
        for (const auto & c : valid) {
          if (!best || c.roll < best->roll) {
            best = &c;
          }
        }
      }
      chosen = best->idx;
    }
  }

  Eigen::Vector3d t_cam;
  cv::cv2eigen(tvecs[chosen], t_cam);
  cv::Mat rmat;
  cv::Rodrigues(rvecs[chosen], rmat);
  Eigen::Matrix3d R_a2c;
  cv::cv2eigen(rmat, R_a2c);

  const Eigen::Vector3d xyz_gimbal = R_c2g_ * t_cam + t_c2g_;
  out.xyz_world = R_g2w_ * xyz_gimbal;
  const Eigen::Matrix3d R_a2w = R_c2w_ * R_a2c;
  out.yaw_world = tools::limit_rad(tools::eulers(R_a2w, 2, 1, 0)[0]);
  out.valid = out.xyz_world.allFinite() && std::isfinite(out.yaw_world);
  return out;
}

}  // namespace pixel_auto_aim
