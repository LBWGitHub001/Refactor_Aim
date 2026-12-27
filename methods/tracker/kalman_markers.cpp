#include "methods/tracker/kalman_markers.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include <opencv2/core.hpp>

#include "methods/armor.hpp"
#include "methods/planner/ballistics_poly.hpp"
#include "methods/planner/trajectory.hpp"

namespace tools::viz
{
namespace
{
constexpr double LIGHTBAR_LENGTH = 56e-3;
constexpr double BIG_ARMOR_WIDTH = 230e-3;
constexpr double SMALL_ARMOR_WIDTH = 135e-3;
constexpr double ARMOR_THICKNESS = 0.01;
constexpr double kGravity = 9.7833;
constexpr double kMinVx = 1e-6;
constexpr int kMaxArmorSlots = 4;

Eigen::Quaterniond armor_quat(double yaw, auto_aim::ArmorName name)
{
  const double pitch =
    (name == auto_aim::ArmorName::outpost) ? -15.0 * CV_PI / 180.0 : 15.0 * CV_PI / 180.0;
  const double sy = std::sin(yaw);
  const double cy = std::cos(yaw);
  const double sp = std::sin(pitch);
  const double cp = std::cos(pitch);
  // clang-format off
  Eigen::Matrix3d R;
  R << cy * cp, -sy, cy * sp,
       sy * cp,  cy, sy * sp,
           -sp,   0,      cp;
  // clang-format on
  return Eigen::Quaterniond(R);
}

omniscope::Vector3 v3(const Eigen::Vector3d & p)
{
  return {
    static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
}

omniscope::Quaternion q4(const Eigen::Quaterniond & q)
{
  return {
    static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()),
    static_cast<float>(q.w())};
}

struct BallisticStep
{
  double vx;
  double z;
  double vz;
};

bool ballistic_deriv(const BallisticStep & s, double k, BallisticStep & ds)
{
  if (s.vx <= kMinVx) return false;
  const double v = std::hypot(s.vx, s.vz);
  ds.vx = -k * v;
  ds.z = s.vz / s.vx;
  ds.vz = (-kGravity - k * v * s.vz) / s.vx;
  return true;
}

BallisticStep ballistic_add(const BallisticStep & s, const BallisticStep & ds, double scale)
{
  return {s.vx + scale * ds.vx, s.z + scale * ds.z, s.vz + scale * ds.vz};
}

}  // namespace

std::vector<omniscope::Marker> kalman_markers(const auto_aim::TrackState & target)
{
  std::vector<omniscope::Marker> out;
  const Eigen::VectorXd x = target.ekf_x();
  if (x.size() < 15) return out;

  const Eigen::Vector3d center{x[0], x[2], x[4]};
  const Eigen::Vector3d vel{x[1], x[3], x[5]};
  const double w = x[7];

  out.push_back(omniscope::Marker::make_sphere(v3(center), 0.04f, {1.0f, 0.45f, 0.1f, 1.0f})
                  .set_ns("kalman.center")
                  .set_id(0)
                  .set_frame("world"));

  const double vnorm = vel.norm();
  if (vnorm > 1e-6) {
    const double shaft = std::min(0.8, std::max(0.05, vnorm * 0.15));
    const Eigen::Vector3d tip = center + vel.normalized() * shaft;
    out.push_back(
      omniscope::Marker::make_arrow(v3(center), v3(tip), {0.2f, 0.9f, 0.3f, 1.0f}, 0.02f, 0.05f)
        .set_ns("kalman.vel")
        .set_id(1)
        .set_frame("world"));
  } else {
    out.push_back(omniscope::Marker::make_delete("kalman.vel", 1).set_frame("world"));
  }

  if (std::abs(w) > 1e-4) {
    Eigen::Vector3d spin_dir{0, 0, w >= 0 ? 1.0 : -1.0};
    const double shaft = std::min(0.4, 0.08 + std::abs(w) * 0.05);
    const Eigen::Vector3d tip = center + spin_dir * shaft;
    out.push_back(
      omniscope::Marker::make_arrow(v3(center), v3(tip), {0.9f, 0.3f, 0.9f, 1.0f}, 0.02f, 0.05f)
        .set_ns("kalman.spin")
        .set_id(2)
        .set_frame("world"));
  } else {
    out.push_back(omniscope::Marker::make_delete("kalman.spin", 2).set_frame("world"));
  }

  const auto plates = target.armor_xyza_list();
  const double width =
    (target.armor_type == auto_aim::ArmorType::big) ? BIG_ARMOR_WIDTH : SMALL_ARMOR_WIDTH;
  const Eigen::Vector3d box_scale{ARMOR_THICKNESS, width, LIGHTBAR_LENGTH};

  std::vector<omniscope::Vector3> spokes;
  spokes.reserve(plates.size() * 2);
  for (std::size_t i = 0; i < plates.size(); ++i) {
    const Eigen::Vector3d p{plates[i][0], plates[i][1], plates[i][2]};
    const double yaw = plates[i][3];
    auto box = omniscope::Marker::make_cube(
      v3(p), v3(box_scale), {0.25f, 0.55f, 1.0f, 0.9f});
    box.pose.orientation = q4(armor_quat(yaw, target.name));
    box.set_ns("kalman.armor").set_id(static_cast<int32_t>(10 + i)).set_frame("world");
    out.push_back(std::move(box));
    spokes.push_back(v3(center));
    spokes.push_back(v3(p));
  }
  for (int i = static_cast<int>(plates.size()); i < kMaxArmorSlots; ++i) {
    out.push_back(
      omniscope::Marker::make_delete("kalman.armor", 10 + i).set_frame("world"));
  }
  if (!spokes.empty()) {
    out.push_back(omniscope::Marker::make_line_list(spokes, {0.6f, 0.6f, 0.65f, 0.75f}, 0.004f)
                    .set_ns("kalman.armor")
                    .set_id(3)
                    .set_frame("world"));
  } else {
    out.push_back(omniscope::Marker::make_delete("kalman.armor", 3).set_frame("world"));
  }

  return out;
}

std::vector<omniscope::Marker> kalman_markers_clear()
{
  std::vector<omniscope::Marker> out;
  out.reserve(4 + kMaxArmorSlots);
  out.push_back(omniscope::Marker::make_delete("kalman.center", 0).set_frame("world"));
  out.push_back(omniscope::Marker::make_delete("kalman.vel", 1).set_frame("world"));
  out.push_back(omniscope::Marker::make_delete("kalman.spin", 2).set_frame("world"));
  out.push_back(omniscope::Marker::make_delete("kalman.armor", 3).set_frame("world"));
  for (int i = 0; i < kMaxArmorSlots; ++i) {
    out.push_back(omniscope::Marker::make_delete("kalman.armor", 10 + i).set_frame("world"));
  }
  return out;
}

std::vector<omniscope::Marker> ballistics_markers(
  double yaw, double pitch_up, double bullet_speed, double dist,
  const Eigen::Vector4d * aim_xyza)
{
  std::vector<omniscope::Marker> out;
  if (!std::isfinite(yaw) || !std::isfinite(pitch_up) || !std::isfinite(dist)) {
    return out;
  }

  const double v0 = (std::isfinite(bullet_speed) && bullet_speed > 1.0) ? bullet_speed : 22.0;
  const double d_max = std::clamp(dist, 0.2, 15.0);
  const auto snap = tools::ballistics_snapshot();
  const double k = (snap.fallback_k > 0.0) ? snap.fallback_k : tools::kDragCoefficientSmall;

  constexpr int kSamples = 25;
  const double dx = d_max / static_cast<double>(kSamples - 1);
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);

  std::vector<omniscope::Vector3> pts;
  pts.reserve(kSamples);
  BallisticStep s{v0 * std::cos(pitch_up), 0.0, v0 * std::sin(pitch_up)};
  pts.push_back(v3(Eigen::Vector3d::Zero()));

  for (int i = 1; i < kSamples; ++i) {
    BallisticStep k1{}, k2{}, k3{}, k4{};
    if (!ballistic_deriv(s, k, k1)) break;
    if (!ballistic_deriv(ballistic_add(s, k1, 0.5 * dx), k, k2)) break;
    if (!ballistic_deriv(ballistic_add(s, k2, 0.5 * dx), k, k3)) break;
    if (!ballistic_deriv(ballistic_add(s, k3, dx), k, k4)) break;

    s.vx += dx / 6.0 * (k1.vx + 2.0 * k2.vx + 2.0 * k3.vx + k4.vx);
    s.z += dx / 6.0 * (k1.z + 2.0 * k2.z + 2.0 * k3.z + k4.z);
    s.vz += dx / 6.0 * (k1.vz + 2.0 * k2.vz + 2.0 * k3.vz + k4.vz);
    if (!std::isfinite(s.vx) || !std::isfinite(s.z) || !std::isfinite(s.vz)) break;

    const double r = static_cast<double>(i) * dx;
    pts.push_back(v3({r * cy, r * sy, s.z}));
  }

  if (pts.size() >= 2) {
    out.push_back(
      omniscope::Marker::make_line_strip(pts, {1.0f, 0.85f, 0.1f, 0.95f}, 0.015f)
        .set_ns("kalman.ballistics")
        .set_id(20)
        .set_frame("world"));
  } else {
    out.push_back(omniscope::Marker::make_delete("kalman.ballistics", 20).set_frame("world"));
  }

  if (aim_xyza != nullptr && aim_xyza->head<3>().allFinite()) {
    out.push_back(
      omniscope::Marker::make_sphere(v3(aim_xyza->head<3>()), 0.035f, {1.0f, 0.15f, 0.15f, 1.0f})
        .set_ns("kalman.ballistics")
        .set_id(21)
        .set_frame("world"));
  } else {
    out.push_back(omniscope::Marker::make_delete("kalman.ballistics", 21).set_frame("world"));
  }

  return out;
}

std::vector<omniscope::Marker> ballistics_markers_clear()
{
  return {
    omniscope::Marker::make_delete("kalman.ballistics", 20).set_frame("world"),
    omniscope::Marker::make_delete("kalman.ballistics", 21).set_frame("world"),
  };
}

}  // namespace tools::viz
