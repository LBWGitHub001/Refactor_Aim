#include <chrono>
#include <cmath>
#include <list>
#include <stdexcept>

#include "modules/math/extended_kalman_filter.hpp"
#include "modules/target/target.hpp"
#include "modules/tracker/track_state.hpp"

namespace
{
void Check(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}
}  // namespace

int main()
{
  using namespace auto_aim;
  Armor a(blue, one, 0.95F, cv::Rect(0, 0, 20, 10), {{0, 0}, {20, 0}, {20, 10}, {0, 10}});
  a.name = one;
  a.type = small;
  a.color = blue;
  a.center = {720, 540};
  a.priority = second;
  a.xyz_in_world = {3, 0, 0};
  a.ypr_in_world.setZero();
  a.ypd_in_world = {0, 0, 3};
  auto far = a;
  far.center.x += 100;
  far.type = big;
  auto urgent = far;
  urgent.priority = first;
  urgent.type = small;
  urgent.name = two;
  auto ally = urgent;
  ally.color = red;
  std::list<Armor> candidates{ally, far, a, urgent};
  Target::rank(candidates, blue);
  Check(
    candidates.size() == 3 && candidates.front().name == two && candidates.back().type == big,
    "滤色与排序");
  Check(Target::select(candidates, std::nullopt).size() == 1, "首次捕获");
  const auto matched = Target::select(candidates, ArmorIdentity{one, small});
  Check(
    matched.size() == 1 && matched.front().name == one && matched.front().type == small &&
      candidates.size() == 3,
    "身份匹配保留原始列表");
  Target::lock(candidates, one);
  Check(candidates.size() == 2, "锁定兵种");
  Check(!Target::associate(a, {}), "空预测");
  Check(Target::associate(a, {{3, 0, 0, 1}, {3, 0, 0, 0}}) == 1, "两块预测板关联");

  // 规划侧预测快照不应写回跟踪线程。
  const auto now = std::chrono::steady_clock::now();
  TrackState state(
    a, now, 0.2, 4, Eigen::VectorXd::Ones(11), EkfParams{1, 1, 0.01, 0.01, 0.01, true});
  auto copy = state;
  copy.predict(now + std::chrono::milliseconds(100), Eigen::Vector2d(1, 2));
  Check(std::abs(copy.ekf_x()[1] - 0.1) < 1e-8 && state.ekf_x()[1] == 0, "预测快照隔离");

  // 一维观测验证通用 EKF 不依赖装甲板观测的维数。
  const auto unit = Eigen::MatrixXd::Identity(1, 1).eval();
  modules::math::ExtendedKalmanFilter filter(Eigen::VectorXd::Zero(1), unit);
  filter.control(unit, Eigen::VectorXd::Ones(1), unit);
  filter.update(Eigen::VectorXd::Zero(1), unit, unit);
  Check(std::abs(filter.x[0] - 1.0 / 3) < 1e-9, "一维控制与校正");
}
