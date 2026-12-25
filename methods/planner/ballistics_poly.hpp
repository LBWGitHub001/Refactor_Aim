/// @file ballistics_poly.hpp
/// @brief ballistics-main 离线拟合弹道表的运行时模型，以及进程内全局模型的安装接口。
#ifndef METHODS_PLANNER_BALLISTICS_POLY_HPP
#define METHODS_PLANNER_BALLISTICS_POLY_HPP

#include <array>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace tools
{

struct BallisticsRow
{
  double v = 0.0;                  ///< 弹速，单位 m/s
  std::array<double, 10> pitch{};  ///< 10 个 pitch 系数，输出单位度（相对视线抬高量）
  std::array<double, 10> time{};   ///< 10 个 time 系数，输出单位 s
};

/// @brief 拟合表模型：按弹速插值取系数，再按水平距离与高度差求 pitch 与飞行时间。
class BallisticsPoly
{
public:
  static constexpr std::size_t kCoefNum = 10;
  static constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

  bool load_csv(const std::string & path, std::string * err = nullptr);
  bool load_rows(std::vector<BallisticsRow> rows, std::string * err = nullptr);
  void set_range(double x_min, double x_max, double y_min, double y_max);

  bool empty() const { return rows_.empty(); }
  std::size_t size() const { return rows_.size(); }
  double v_min() const { return rows_.empty() ? 0.0 : rows_.front().v; }
  double v_max() const { return rows_.empty() ? 0.0 : rows_.back().v; }
  double x_min() const { return x_min_; }
  double x_max() const { return x_max_; }
  double y_min() const { return y_min_; }
  double y_max() const { return y_max_; }

  bool solve(
    double v0, double d, double h, double & pitch_rad, double & fly_time,
    std::string * note = nullptr) const;

  static double eval(const std::array<double, kCoefNum> & c, double x, double y);

private:
  std::vector<BallisticsRow> rows_;
  double x_min_ = 0.5, x_max_ = 15.0, y_min_ = -2.0, y_max_ = 2.0;
};

struct BallisticsSnapshot
{
  std::shared_ptr<const BallisticsPoly> model;
  double fallback_k = 0.0;
};

void install_ballistics_model(std::shared_ptr<const BallisticsPoly> model);
std::shared_ptr<const BallisticsPoly> ballistics_model();
BallisticsSnapshot ballistics_snapshot();

constexpr double kUseConfiguredDrag = -1.0;

double ballistics_fallback_k();
void set_ballistics_fallback_k(double k);

void set_ballistics_logger(std::function<void(const std::string &)> logger);
void ballistics_log(const std::string & category, const std::string & msg);

/// @brief 纯参数安装接口（不读 YAML）：由 Planner / Aimer 从已组装的 *Params 调用。
/// @param model "poly" 或 "rk4"/空串（空或 "rk4" 表示使用内置解析解/RK4）
/// @param csv_path 已解析的 CSV 路径
/// @param fallback_k 超出拟合域时的回退阻力系数 k（1/m）
/// @param x_range 水平距离拟合域 [min, max] (m)
/// @param y_range 高度差拟合域 [min, max] (m)
void configure_ballistics(
  const std::string & model, const std::string & csv_path, double fallback_k = 0.0,
  const std::array<double, 2> & x_range = {0.5, 15.0},
  const std::array<double, 2> & y_range = {-2.0, 2.0});

}  // namespace tools

#endif  // METHODS_PLANNER_BALLISTICS_POLY_HPP
