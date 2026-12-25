#ifndef METHODS_PARAMS_BALLISTICS_PARAMS_HPP
#define METHODS_PARAMS_BALLISTICS_PARAMS_HPP

#include <array>
#include <string>

namespace auto_aim
{

struct BallisticsParams
{
  std::string model;                         // "poly" 或 "rk4"/空串
  std::string csv;                           // 已解析路径的 CSV 文件
  std::array<double, 2> x_range{0.5, 15.0};  // 水平距离拟合域 [m]
  std::array<double, 2> y_range{-2.0, 2.0};  // 高度差拟合域 [m]
  double fallback_k = 0.0;                   // 域外回退阻力系数 [1/m]
};

}  // namespace auto_aim

#endif  // METHODS_PARAMS_BALLISTICS_PARAMS_HPP
