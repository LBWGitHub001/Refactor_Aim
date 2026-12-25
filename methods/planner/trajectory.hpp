#ifndef METHODS_PLANNER_TRAJECTORY_HPP
#define METHODS_PLANNER_TRAJECTORY_HPP

#include "methods/planner/ballistics_poly.hpp"

namespace tools
{
constexpr double kDragCoefficientSmall = 0.01875;  ///< 17 mm / 3.2 g / 16.8 mm / Cd=0.47
constexpr double kDragCoefficientBig = 0.00513;    ///< 42 mm / 43 g / 42.5 mm / Cd=0.27

struct Trajectory
{
  bool unsolvable;
  double fly_time;
  double pitch;            // 抬头为正
  bool used_poly = false;  // 是否命中拟合多项式表

  Trajectory(
    const double v0, const double d, const double h,
    const double drag_coefficient = kUseConfiguredDrag);
};

}  // namespace tools

#endif  // METHODS_PLANNER_TRAJECTORY_HPP
