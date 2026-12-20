/// 单帧 4-DOF BA：无噪重投影应恢复偏航角和距离。
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>
#include <string>

#include "methods/tracker/solver/solver.hpp"
#include "modules/params/assemble.hpp"
#include "tools/math_tools.hpp"

namespace
{
void Check(bool ok, const std::string & message)
{
  if (!ok) throw std::runtime_error(message);
}

auto_aim::TrackParams load_params()
{
  const std::string path = std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml";
  return modules::assemble_track(modules::ParamTable::from_yaml(YAML::LoadFile(path)));
}
}  // namespace

int main()
{
  auto_aim::Solver solver(load_params());
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());

  const Eigen::Vector3d xyz(3.2, 0.15, 0.05);
  const double yaw = 20.0 * CV_PI / 180.0;
  auto points = solver.reproject_armor(xyz, yaw, auto_aim::small, auto_aim::one);

  auto_aim::Armor armor(auto_aim::blue, auto_aim::one, 0.95F, cv::Rect(0, 0, 20, 20), points);
  armor.type = auto_aim::small;
  solver.solve(armor);

  Check(
    std::abs(tools::limit_rad(armor.ypr_in_world[0] - yaw)) < 1.0 * CV_PI / 180.0, "BA 恢复 yaw");
  Check(std::abs(armor.xyz_in_world.norm() - xyz.norm()) < 0.05, "BA 恢复距离");
  Check(armor.reproj_error >= 0.0 && armor.reproj_error < 1.0, "BA 重投影误差");

  auto_aim::Armor balance = armor;
  balance.type = auto_aim::big;
  balance.name = auto_aim::three;
  balance.points = solver.reproject_armor(xyz, yaw, auto_aim::big, auto_aim::three);
  solver.solve(balance);
  Check(balance.yaw_raw == balance.ypr_in_world[0], "平衡板跳过 BA，yaw 保持 PnP");
  return 0;
}
