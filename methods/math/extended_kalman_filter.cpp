#include "methods/math/extended_kalman_filter.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace modules::math
{
ExtendedKalmanFilter::ExtendedKalmanFilter(
  const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add)
: x(x0), P(P0), I(Eigen::MatrixXd::Identity(x0.rows(), x0.rows())), x_add(x_add)
{
  data["residual_yaw"] = 0.0;
  data["residual_pitch"] = 0.0;
  data["residual_distance"] = 0.0;
  data["residual_angle"] = 0.0;
  data["nis"] = 0.0;
  data["nees"] = 0.0;
  data["nis_fail"] = 0.0;
  data["nees_fail"] = 0.0;
  data["recent_nis_failures"] = 0.0;
}

void ExtendedKalmanFilter::control(
  const Eigen::MatrixXd & B, const Eigen::VectorXd & u, const Eigen::MatrixXd & M)
{
  x = x_add(x, B * u);
  P += B * M * B.transpose();
}

Eigen::VectorXd ExtendedKalmanFilter::predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q)
{
  return predict(F, Q, [&](const Eigen::VectorXd & x) { return F * x; });
}

Eigen::VectorXd ExtendedKalmanFilter::predict(
  const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f)
{
  P = F * P * F.transpose() + Q;
  x = f(x);
  return x;
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  return update(z, H, R, [&](const Eigen::VectorXd & x) { return H * x; }, z_subtract);
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  Eigen::VectorXd x_prior = x;
  Eigen::MatrixXd P_prior = P;

  // 先验新息：IMM 的模式似然使用这一步的 NIS 与对数似然。
  Eigen::VectorXd residual = z_subtract(z, h(x_prior));
  Eigen::MatrixXd S = H * P_prior * H.transpose() + R;
  double nis = 0.0;
  double logdet = 0.0;
  Eigen::LLT<Eigen::MatrixXd> llt(S);
  if (llt.info() == Eigen::Success) {
    nis = residual.dot(llt.solve(residual));
    logdet = 2.0 * llt.matrixL().nestedExpression().diagonal().array().log().sum();
  } else {
    nis = residual.transpose() * S.ldlt().solve(residual);
    logdet = std::log(std::max(1e-300, std::abs(S.determinant())));
  }
  last_nis = nis;
  last_log_likelihood =
    -0.5 * (static_cast<double>(z.size()) * std::log(2.0 * M_PI) + logdet + nis);

  Eigen::MatrixXd K = P_prior * H.transpose() * S.inverse();

  // Stable Computation of the Posterior Covariance (Joseph form)
  P = (I - K * H) * P_prior * (I - K * H).transpose() + K * R * K.transpose();

  x = x_add(x_prior, K * residual);

  // NEES = dx^T P^+ dx，兼容前哨站零方差方向。
  const Eigen::VectorXd dx = x - x_prior;
  const Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> P_cod(P);
  const double nees = dx.dot(P_cod.solve(dx));

  // χ²(0.95)：NIS 自由度 4，NEES 自由度 9
  constexpr double nis_threshold = 9.4877;
  constexpr double nees_threshold = 16.919;

  if (nis > nis_threshold) nis_count_++, data["nis_fail"] = 1;
  if (nees > nees_threshold) nees_count_++, data["nees_fail"] = 1;
  total_count_++;

  recent_nis_failures.push_back(nis > nis_threshold ? 1 : 0);

  if (recent_nis_failures.size() > window_size) {
    recent_nis_failures.pop_front();
  }

  int recent_failures = std::accumulate(recent_nis_failures.begin(), recent_nis_failures.end(), 0);
  double recent_rate = static_cast<double>(recent_failures) / recent_nis_failures.size();

  // 小维度观测同样可用；缺失分量不访问越界。
  constexpr const char * keys[] = {
    "residual_yaw", "residual_pitch", "residual_distance", "residual_angle"};
  for (int i = 0; i < 4; ++i) {
    data[keys[i]] = i < residual.size() ? residual[i] : 0.0;
  }
  data["nis"] = nis;
  data["nees"] = nees;
  data["recent_nis_failures"] = recent_rate;

  return x;
}

}  // namespace modules::math