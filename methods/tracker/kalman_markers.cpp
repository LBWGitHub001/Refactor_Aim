#include "methods/tracker/kalman_markers.hpp"

#include <cmath>
#include <string>

#include <opencv2/core.hpp>

#include "methods/armor.hpp"

namespace tools::viz
{
namespace
{
constexpr double LIGHTBAR_LENGTH = 56e-3;
constexpr double BIG_ARMOR_WIDTH = 230e-3;
constexpr double SMALL_ARMOR_WIDTH = 135e-3;
constexpr double ARMOR_THICKNESS = 0.01;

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

}  // namespace

std::vector<omniscope::Marker> kalman_markers(const auto_aim::TrackState & target)
{
  std::vector<omniscope::Marker> out;
  const Eigen::VectorXd x = target.ekf_x();
  if (x.size() < 18) return out;

  const Eigen::Vector3d center{x[0], x[3], x[6]};
  const Eigen::Vector3d vel{x[1], x[4], x[7]};
  const double w = x[10];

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
  if (!spokes.empty()) {
    out.push_back(omniscope::Marker::make_line_list(spokes, {0.6f, 0.6f, 0.65f, 0.75f}, 0.004f)
                    .set_ns("kalman.armor")
                    .set_id(3)
                    .set_frame("world"));
  }

  return out;
}

}  // namespace tools::viz
