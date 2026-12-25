#ifndef MODULES_MATH_EXTENDED_KALMAN_FILTER_HPP
#define MODULES_MATH_EXTENDED_KALMAN_FILTER_HPP

#include <Eigen/Dense>
#include <deque>
#include <functional>
#include <map>
#include <string>

namespace modules::math
{
/// 动态维度 EKF。状态模型、观测模型及角度差由调用方提供。
class ExtendedKalmanFilter
{
public:
  Eigen::VectorXd x;
  Eigen::MatrixXd P;

  ExtendedKalmanFilter() = default;

  ExtendedKalmanFilter(
    const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a + b; });

  /// 在预测后注入控制量及其独立噪声，调用方应独占滤波器。
  /// @param B 控制矩阵，行数等于状态维数
  /// @param u 控制向量，维数等于 B 的列数
  /// @param M 控制向量的协方差
  void control(const Eigen::MatrixXd & B, const Eigen::VectorXd & u, const Eigen::MatrixXd & M);

  Eigen::VectorXd predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q);

  Eigen::VectorXd predict(
    const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f);

  Eigen::VectorXd update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a - b; });

  Eigen::VectorXd update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a - b; });

  std::map<std::string, double> data;  //卡方检验数据
  /// 最近 window_size 次更新的 NIS 判决，1 表示超阈值。
  std::deque<int> recent_nis_failures{0};
  /// NIS 滑动窗口长度。默认 200，与 auto_aim_ IMM 一致（约 2 s）。
  size_t window_size = 200;
  double last_nis = 0.0;
  double last_log_likelihood = -1e300;

private:
  Eigen::MatrixXd I;
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add;

  int nees_count_ = 0;
  int nis_count_ = 0;
  int total_count_ = 0;
};

}  // namespace modules::math

#endif  // MODULES_MATH_EXTENDED_KALMAN_FILTER_HPP