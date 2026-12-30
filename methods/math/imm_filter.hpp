#ifndef METHODS_MATH_IMM_FILTER_HPP
#define METHODS_MATH_IMM_FILTER_HPP

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>

#include "methods/math/extended_kalman_filter.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{

// CV(15) + Singer-CA(18) 2 模型交互多模型滤波器：
//   CV(15): [0..7 运动学 (x,vx,y,vy,z,vz,yaw,w), 8..11 r0..r3, 12..14 h1..h3]
//   CA(18): [0..7 运动学, 8..14 几何(r0..r3, h1..h3), 15..17 ax,ay,az]
class CvCaImm
{
public:
  static constexpr int kCvDim = 15;
  static constexpr int kCaDim = 18;
  static constexpr int kAccStart = 15;

  struct Diagnostics
  {
    double mu_cv = 0.6;
    double mu_ca = 0.4;
    double loglik_cv = 0.0;
    double loglik_ca = 0.0;
    double loglik_diff = 0.0;
    double nis_cv = 0.0;
    double nis_ca = 0.0;
    double a_norm = 0.0;
    double v_norm = 0.0;
    double dt = 0.0;
  };

  CvCaImm() = default;

  void init(
    const Eigen::VectorXd & x15, const Eigen::VectorXd & p0_15, double p0_accel, double pi_cv,
    double pi_ca, double mu_cv, double ca_tau = 0.5, double huber_k = 3.0,
    double accel_retention = 0.0, double ca_tau_pred = -1.0)
  {
    pi_cv_ = std::clamp(pi_cv, 0.5, 0.9999);
    pi_ca_ = std::clamp(pi_ca, 0.5, 0.9999);

    constexpr double kDtRef = 0.0125;
    l_cv_ = -std::log(pi_cv_) / kDtRef;
    l_ca_ = -std::log(pi_ca_) / kDtRef;

    p0_accel_ = p0_accel;
    ca_tau_ = ca_tau;
    ca_tau_pred_ = (ca_tau_pred > 0.0) ? ca_tau_pred : ca_tau;
    huber_k_ = huber_k;
    accel_retention_ = std::clamp(accel_retention, 0.0, 1.0);
    has_predicted_ = false;

    const double p0 = std::clamp(mu_cv, 0.05, 0.95);
    mu_ << p0, 1.0 - p0;
    c_ = mu_;

    auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) {
      Eigen::VectorXd c = a + b;
      c[6] = tools::limit_rad(c[6]);
      return c;
    };

    Eigen::VectorXd x_cv = Eigen::VectorXd::Zero(kCvDim);
    x_cv.head(std::min<int>(kCvDim, static_cast<int>(x15.size()))) =
      x15.head(std::min<int>(kCvDim, static_cast<int>(x15.size())));
    Eigen::VectorXd p_cv = Eigen::VectorXd::Zero(kCvDim);
    p_cv.head(std::min<int>(kCvDim, static_cast<int>(p0_15.size()))) =
      p0_15.head(std::min<int>(kCvDim, static_cast<int>(p0_15.size())));

    Eigen::VectorXd x_ca = Eigen::VectorXd::Zero(kCaDim);
    x_ca.head(kCvDim) = x_cv;
    Eigen::VectorXd p_ca = Eigen::VectorXd::Zero(kCaDim);
    p_ca.head(kCvDim) = p_cv;
    p_ca[kAccStart + 0] = p0_accel;
    p_ca[kAccStart + 1] = p0_accel;
    p_ca[kAccStart + 2] = std::min(p0_accel, 0.25);

    cv_ = modules::math::ExtendedKalmanFilter(x_cv, p_cv.asDiagonal(), x_add);
    ca_ = modules::math::ExtendedKalmanFilter(x_ca, p_ca.asDiagonal(), x_add);
    x_ = x_ca;
    P_ = p_ca.asDiagonal();
  }

  void set_yaw_rate(double value)
  {
    if (cv_.x.size() > 7) cv_.x[7] = value;
    if (ca_.x.size() > 7) ca_.x[7] = value;
    if (x_.size() > 7) x_[7] = value;
  }

  void reset_z_state(double z_val)
  {
    if (cv_.x.size() >= 6 && cv_.P.rows() >= 6 && cv_.P.cols() >= 6) {
      cv_.x[4] = z_val;
      cv_.x[5] = 0.0;
      cv_.P(4, 5) = 0.0;
      cv_.P(5, 4) = 0.0;
    }
    if (ca_.x.size() >= kCaDim && ca_.P.rows() >= kCaDim && ca_.P.cols() >= kCaDim) {
      ca_.x[4] = z_val;
      ca_.x[5] = 0.0;
      ca_.x[kAccStart + 2] = 0.0;
      ca_.P(4, 5) = 0.0;
      ca_.P(5, 4) = 0.0;
      ca_.P(4, kAccStart + 2) = 0.0;
      ca_.P(kAccStart + 2, 4) = 0.0;
      ca_.P(5, kAccStart + 2) = 0.0;
      ca_.P(kAccStart + 2, 5) = 0.0;
    }
    combine(has_predicted_ ? c_ : mu_);
  }

  void predict(
    double dt, double q_xyz, double q_yaw, double q_jerk, double q_yaw_ca = -1.0,
    const std::optional<Eigen::Vector2d> & acc = std::nullopt, double m_ax = 10.0,
    double m_ay = 10.0)
  {
    if (dt <= 1e-6) return;
    diag_.dt = dt;

    const Eigen::Matrix2d Pi = transition_matrix(dt);
    const Eigen::Vector2d mu_prev = has_predicted_ ? c_ : mu_;

    c_[0] = std::max(Pi(0, 0) * mu_prev[0] + Pi(1, 0) * mu_prev[1], 1e-300);
    c_[1] = std::max(Pi(0, 1) * mu_prev[0] + Pi(1, 1) * mu_prev[1], 1e-300);
    c_ /= c_.sum();

    const Eigen::VectorXd x_cv = cv_.x;
    const Eigen::VectorXd x_ca = ca_.x;
    const Eigen::MatrixXd P_cv = cv_.P;
    const Eigen::MatrixXd P_ca = ca_.P;

    const bool controlled = acc.has_value() && acc->allFinite();

    Eigen::VectorXd x0;
    Eigen::MatrixXd P0;

    // 1) CV 交互混合 + 预测
    Eigen::Vector2d w_cv(Pi(0, 0) * mu_prev[0] / c_[0], Pi(1, 0) * mu_prev[1] / c_[0]);
    mix_cv(w_cv, x_cv, x_ca, P_cv, P_ca, x0, P0);
    cv_.x = x0;
    cv_.P = P0;
    const Eigen::MatrixXd F_cv = cv_F(dt);
    Eigen::MatrixXd Q_cv = cv_Q(dt, q_xyz, q_yaw);
    if (controlled) {
      Q_cv.topLeftCorner(4, 4).setZero();
    }
    cv_.predict(F_cv, Q_cv, [&](const Eigen::VectorXd & x) {
      Eigen::VectorXd y = F_cv * x;
      y[6] = tools::limit_rad(y[6]);
      return y;
    });

    // 2) Singer-CA 交互混合 + 预测
    Eigen::Vector2d w_ca(Pi(0, 1) * mu_prev[0] / c_[1], Pi(1, 1) * mu_prev[1] / c_[1]);
    mix_ca(w_ca, x_cv, x_ca, P_cv, P_ca, x0, P0, accel_retention_);
    ca_.x = x0;
    ca_.P = P0;
    const double qy_ca = (q_yaw_ca > 0.0) ? q_yaw_ca : q_yaw;
    const Eigen::MatrixXd F_ca = ca_F(dt, ca_tau_);
    Eigen::MatrixXd Q_ca = ca_Q(dt, q_jerk, qy_ca, ca_tau_);
    if (controlled) {
      for (int axis = 0; axis < 2; ++axis) {
        const int ip = 2 * axis;
        const int iv = ip + 1;
        const int ia = kAccStart + axis;
        Q_ca(ip, ip) = Q_ca(ip, iv) = Q_ca(iv, ip) = Q_ca(iv, iv) = 0.0;
        Q_ca(ip, ia) = Q_ca(ia, ip) = Q_ca(iv, ia) = Q_ca(ia, iv) = 0.0;
      }
    }
    ca_.predict(F_ca, Q_ca, [&](const Eigen::VectorXd & x) {
      Eigen::VectorXd y = F_ca * x;
      y[6] = tools::limit_rad(y[6]);
      return y;
    });

    if (controlled) {
      Eigen::MatrixXd B_cv = Eigen::MatrixXd::Zero(kCvDim, 2);
      B_cv(0, 0) = B_cv(2, 1) = 0.5 * dt * dt;
      B_cv(1, 0) = B_cv(3, 1) = dt;
      Eigen::MatrixXd B_ca = Eigen::MatrixXd::Zero(kCaDim, 2);
      B_ca(0, 0) = B_ca(2, 1) = 0.5 * dt * dt;
      B_ca(1, 0) = B_ca(3, 1) = dt;
      const Eigen::Matrix2d M = Eigen::Vector2d(m_ax, m_ay).asDiagonal();
      cv_.control(B_cv, *acc, M);
      ca_.control(B_ca, *acc, M);
    }

    has_predicted_ = true;
    combine(c_);
  }

  void update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & R,
    const std::function<Eigen::MatrixXd(const Eigen::VectorXd &)> & H_of,
    const std::function<Eigen::Vector4d(const Eigen::VectorXd &)> & h_of,
    const std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> &
      z_subtract,
    const Eigen::MatrixXd * R_lik = nullptr,
    const std::function<void(Eigen::VectorXd &)> & clamp_fn = nullptr)
  {
    const Eigen::MatrixXd H_cv = H_of(cv_.x);
    const Eigen::VectorXd h_cv = h_of(cv_.x);
    const Eigen::MatrixXd H_ca = H_of(ca_.x);
    const Eigen::VectorXd h_ca = h_of(ca_.x);

    Eigen::MatrixXd R_eff = R;
    Eigen::MatrixXd R_lik_eff;
    if (R_lik != nullptr) R_lik_eff = *R_lik;

    if (huber_k_ > 0.0) {
      const Eigen::VectorXd res_ca = z_subtract(z, h_ca);
      const Eigen::MatrixXd S_ca = H_ca * ca_.P * H_ca.transpose() + R;
      for (int i = 0; i < z.size(); ++i) {
        const double k_i = (i >= 2) ? (0.8 * huber_k_) : huber_k_;
        const double norm_r = std::abs(res_ca[i]) / std::sqrt(std::max(S_ca(i, i), 1e-12));
        if (norm_r > k_i) {
          const double ratio = norm_r / k_i;
          const double scale = (i >= 2 && ratio > 2.0)
                                 ? std::min(2500.0, 0.25 * ratio * ratio * ratio * ratio)
                                 : std::min(400.0, ratio * ratio);
          R_eff(i, i) *= scale;
          if (R_lik != nullptr) R_lik_eff(i, i) *= scale;
        }
      }
    }

    double cv_ll = 0.0, ca_ll = 0.0;
    double cv_nis = 0.0, ca_nis = 0.0;
    const int m = std::min<int>(3, static_cast<int>(z.size()));
    const Eigen::MatrixXd R_sub =
      (R_lik != nullptr) ? R_lik_eff.topLeftCorner(m, m) : R_eff.topLeftCorner(m, m);
    auto calc_ll_sub = [&](
                         const Eigen::VectorXd & h_val, const Eigen::MatrixXd & H_mat,
                         const modules::math::ExtendedKalmanFilter & ekf, double & out_nis) {
      const Eigen::VectorXd res = z_subtract(z, h_val).head(m);
      const Eigen::MatrixXd H_sub = H_mat.topRows(m);
      const Eigen::MatrixXd S = H_sub * ekf.P * H_sub.transpose() + R_sub;
      Eigen::LLT<Eigen::MatrixXd> llt(S);
      if (llt.info() == Eigen::Success) {
        out_nis = res.dot(llt.solve(res));
        const double logdet = 2.0 * llt.matrixL().nestedExpression().diagonal().array().log().sum();
        return -0.5 * (static_cast<double>(m) * std::log(2.0 * M_PI) + logdet + out_nis);
      }
      out_nis = res.transpose() * S.inverse() * res;
      const double logdet = std::log(std::max(1e-300, std::abs(S.determinant())));
      return -0.5 * (static_cast<double>(m) * std::log(2.0 * M_PI) + logdet + out_nis);
    };
    cv_ll = calc_ll_sub(h_cv, H_cv, cv_, cv_nis);
    ca_ll = calc_ll_sub(h_ca, H_ca, ca_, ca_nis);

    cv_.update(z, H_cv, R_eff, [&](const Eigen::VectorXd &) { return h_cv; }, z_subtract);
    ca_.update(z, H_ca, R_eff, [&](const Eigen::VectorXd &) { return h_ca; }, z_subtract);

    if (clamp_fn) {
      clamp_fn(cv_.x);
      clamp_fn(ca_.x);
    }

    const Eigen::Vector2d prior_mu = has_predicted_ ? c_ : mu_;
    has_predicted_ = false;

    Eigen::Vector2d logw;
    logw[0] = std::log(std::max(prior_mu[0], 1e-300)) + cv_ll;
    logw[1] = std::log(std::max(prior_mu[1], 1e-300)) + ca_ll;
    const double mx = logw.maxCoeff();
    if (!std::isfinite(mx)) {
      mu_.setConstant(0.5);
    } else {
      Eigen::Vector2d w = (logw.array() - mx).exp();
      const double sum = w.sum();
      mu_ = (sum > 0.0) ? (w / sum) : Eigen::Vector2d(0.5, 0.5);
      constexpr double kMuMin = 1e-3;
      mu_[0] = std::max(mu_[0], kMuMin);
      mu_[1] = std::max(mu_[1], kMuMin);
      mu_ /= mu_.sum();
    }

    combine(mu_);

    diag_.mu_cv = mu_[0];
    diag_.mu_ca = mu_[1];
    diag_.loglik_cv = cv_ll;
    diag_.loglik_ca = ca_ll;
    diag_.loglik_diff = ca_ll - cv_ll;
    diag_.nis_cv = cv_nis;
    diag_.nis_ca = ca_nis;
    if (x_.size() >= kCaDim) {
      diag_.a_norm = std::sqrt(
        x_[kAccStart + 0] * x_[kAccStart + 0] + x_[kAccStart + 1] * x_[kAccStart + 1] +
        x_[kAccStart + 2] * x_[kAccStart + 2]);
    } else {
      diag_.a_norm = 0.0;
    }
    if (x_.size() >= 6) {
      diag_.v_norm = std::sqrt(x_[1] * x_[1] + x_[3] * x_[3] + x_[5] * x_[5]);
    } else {
      diag_.v_norm = 0.0;
    }
  }

  const Eigen::VectorXd & x() const { return x_; }
  const Eigen::MatrixXd & P() const { return P_; }
  const Eigen::Vector2d & mu() const { return mu_; }
  const modules::math::ExtendedKalmanFilter & cv() const { return cv_; }
  const modules::math::ExtendedKalmanFilter & ca() const { return ca_; }
  const modules::math::ExtendedKalmanFilter & dominant() const
  {
    return mu_[0] >= mu_[1] ? cv_ : ca_;
  }
  const Diagnostics & diagnostics() const { return diag_; }

  Eigen::Vector3d ca_accel() const
  {
    if (ca_.x.size() >= kCaDim) {
      return ca_.x.segment<3>(kAccStart);
    }
    return Eigen::Vector3d::Zero();
  }

  Eigen::Vector3d ca_accel_var() const
  {
    if (ca_.P.rows() >= kCaDim && ca_.P.cols() >= kCaDim) {
      return ca_.P.diagonal().segment<3>(kAccStart);
    }
    return Eigen::Vector3d::Zero();
  }
  double ca_tau() const { return ca_tau_; }
  void set_ca_tau(double tau) { ca_tau_ = tau; }

  Eigen::VectorXd state_at(double dt) const
  {
    if (cv_.x.size() < kCvDim || ca_.x.size() < kCaDim) {
      Eigen::VectorXd x = x_;
      extrapolate(x, dt, false, 0.0);
      return x;
    }
    Eigen::VectorXd x_cv_t = cv_.x;
    extrapolate(x_cv_t, dt, false, 0.0);

    Eigen::VectorXd x_ca_t = ca_.x;
    constexpr double kMaxAccXY = 9.0;
    constexpr double kMaxAccZ = 1.5;
    const double a_xy = std::hypot(x_ca_t[kAccStart + 0], x_ca_t[kAccStart + 1]);
    if (a_xy > kMaxAccXY) {
      const double scale = kMaxAccXY / a_xy;
      x_ca_t[kAccStart + 0] *= scale;
      x_ca_t[kAccStart + 1] *= scale;
    }
    x_ca_t[kAccStart + 2] = std::clamp(x_ca_t[kAccStart + 2], -kMaxAccZ, kMaxAccZ);
    extrapolate(x_ca_t, dt, true, ca_tau_pred_);

    const Eigen::Vector2d w = has_predicted_ ? c_ : mu_;
    Eigen::VectorXd out = Eigen::VectorXd::Zero(kCaDim);
    const double ref_yaw = (w[0] >= w[1]) ? x_cv_t[6] : x_ca_t[6];

    for (int k = 0; k < kCvDim; ++k) {
      if (k != 6) {
        out[k] = w[0] * x_cv_t[k] + w[1] * x_ca_t[k];
      } else {
        const double mean = w[0] * wrap_to(x_cv_t[6], ref_yaw) + w[1] * wrap_to(x_ca_t[6], ref_yaw);
        out[6] = std::atan2(std::sin(mean), std::cos(mean));
      }
    }
    for (int k = kAccStart; k < kCaDim; ++k) {
      out[k] = w[1] * x_ca_t[k];
    }
    return out;
  }

  static void extrapolate(Eigen::VectorXd & x, double dt, bool ca, double tau = 0.0)
  {
    x[0] += x[1] * dt;
    x[2] += x[3] * dt;
    x[4] += x[5] * dt;
    if (ca && x.size() >= kCaDim) {
      double p_a = 0.5 * dt * dt;
      double v_a = dt;
      double a_scale = 1.0;
      if (tau > 0.0) {
        const double adt = std::abs(dt);
        const double rho = std::exp(-adt / tau);
        const double s = tau * (1.0 - rho);
        p_a = tau * adt - tau * s;
        v_a = (dt >= 0.0) ? s : -s;
        a_scale = (dt >= 0.0) ? rho : 1.0;
      }
      for (int axis = 0; axis < 3; ++axis) {
        const int ip = 2 * axis;
        const int iv = ip + 1;
        const int ia = kAccStart + axis;
        const double a = x[ia];
        x[ip] += a * p_a;
        x[iv] += a * v_a;
        x[ia] = a * a_scale;
      }
    }
    x[6] = tools::limit_rad(x[6] + x[7] * dt);
  }

  static Eigen::MatrixXd cv_F(double dt)
  {
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(kCvDim, kCvDim);
    F(0, 1) = F(2, 3) = F(4, 5) = F(6, 7) = dt;
    return F;
  }

  static Eigen::MatrixXd cv_Q(double dt, double v1, double v2)
  {
    const double a = dt * dt * dt * dt / 4.0;
    const double b = dt * dt * dt / 2.0;
    const double c = dt * dt;
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(kCvDim, kCvDim);
    for (int k : {0, 2, 4}) {
      const double v_axis = (k == 4) ? (0.15 * v1) : v1;
      Q(k, k) = a * v_axis;
      Q(k, k + 1) = Q(k + 1, k) = b * v_axis;
      Q(k + 1, k + 1) = c * v_axis;
    }
    Q(6, 6) = a * v2;
    Q(6, 7) = Q(7, 6) = b * v2;
    Q(7, 7) = c * v2;
    return Q;
  }

  static Eigen::MatrixXd ca_F(double dt, double tau = 0.0)
  {
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(kCaDim, kCaDim);
    if (tau <= 0.0) {
      const double half = 0.5 * dt * dt;
      for (int axis = 0; axis < 3; ++axis) {
        const int ip = 2 * axis;
        F(ip, ip + 1) = dt;
        F(ip, kAccStart + axis) = half;
        F(ip + 1, kAccStart + axis) = dt;
      }
    } else {
      const double rho = std::exp(-dt / tau);
      const double s = tau * (1.0 - rho);
      const double p_a = tau * dt - tau * s;
      for (int axis = 0; axis < 3; ++axis) {
        const int ip = 2 * axis;
        F(ip, ip + 1) = dt;
        F(ip, kAccStart + axis) = p_a;
        F(ip + 1, kAccStart + axis) = s;
        F(kAccStart + axis, kAccStart + axis) = rho;
      }
    }
    F(6, 7) = dt;
    return F;
  }

  static Eigen::MatrixXd ca_Q(double dt, double q_jerk, double q_yaw, double tau = 0.0)
  {
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(kCaDim, kCaDim);
    double q_pp, q_pv, q_pa, q_vv, q_va, q_aa;
    const double beta = (tau > 0.0) ? (dt / tau) : 0.0;
    if (tau > 0.0 && beta >= 1e-2) {
      const double alpha = 1.0 / tau;
      const double a2 = alpha * alpha;
      const double a3 = a2 * alpha;
      const double a4 = a3 * alpha;
      const double a5 = a4 * alpha;
      const double e1 = std::exp(-beta);
      const double e2 = e1 * e1;
      const double b2 = beta * beta;
      const double b3 = b2 * beta;
      q_pp = (1.0 - e2 + 2.0 * beta + (2.0 / 3.0) * b3 - 2.0 * b2 - 4.0 * beta * e1) / (2.0 * a5);
      q_pv = (e2 + 1.0 - 2.0 * e1 + 2.0 * beta * e1 - 2.0 * beta + b2) / (2.0 * a4);
      q_pa = (1.0 - e2 - 2.0 * beta * e1) / (2.0 * a3);
      q_vv = (4.0 * e1 - 3.0 - e2 + 2.0 * beta) / (2.0 * a3);
      q_va = (e2 + 1.0 - 2.0 * e1) / (2.0 * a2);
      q_aa = (1.0 - e2) / (2.0 * alpha);
    } else {
      const double dt2 = dt * dt;
      const double dt3 = dt2 * dt;
      const double dt4 = dt3 * dt;
      const double dt5 = dt4 * dt;
      q_pp = dt5 / 20.0;
      q_pv = dt4 / 8.0;
      q_pa = dt3 / 6.0;
      q_vv = dt3 / 3.0;
      q_va = dt2 / 2.0;
      q_aa = dt;
    }

    for (int axis = 0; axis < 3; ++axis) {
      const int ip = 2 * axis;
      const int iv = ip + 1;
      const int ia = kAccStart + axis;
      const double qj = (axis == 2) ? (0.02 * q_jerk) : q_jerk;
      Q(ip, ip) = q_pp * qj;
      Q(ip, iv) = Q(iv, ip) = q_pv * qj;
      Q(ip, ia) = Q(ia, ip) = q_pa * qj;
      Q(iv, iv) = q_vv * qj;
      Q(iv, ia) = Q(ia, iv) = q_va * qj;
      Q(ia, ia) = q_aa * qj;
    }
    const double ya = std::pow(dt, 4) / 4.0;
    const double yb = std::pow(dt, 3) / 2.0;
    const double yc = dt * dt;
    Q(6, 6) = ya * q_yaw;
    Q(6, 7) = Q(7, 6) = yb * q_yaw;
    Q(7, 7) = yc * q_yaw;
    return Q;
  }

private:
  static double wrap_to(double a, double ref)
  {
    return ref + std::atan2(std::sin(a - ref), std::cos(a - ref));
  }

  Eigen::Matrix2d transition_matrix(double dt) const
  {
    const double dt_c = std::min(dt, 1.0);
    const double L = l_cv_ + l_ca_;
    if (L <= 1e-12) return Eigen::Matrix2d::Identity();
    const double e = std::exp(-L * dt_c);
    Eigen::Matrix2d Pi;
    Pi(0, 0) = (l_ca_ + l_cv_ * e) / L;
    Pi(0, 1) = (l_cv_ * (1.0 - e)) / L;
    Pi(1, 0) = (l_ca_ * (1.0 - e)) / L;
    Pi(1, 1) = (l_cv_ + l_ca_ * e) / L;
    for (int i = 0; i < 2; ++i) {
      Pi(i, 0) = std::max(Pi(i, 0), 1e-5);
      Pi(i, 1) = std::max(Pi(i, 1), 1e-5);
      const double rs = Pi(i, 0) + Pi(i, 1);
      Pi(i, 0) /= rs;
      Pi(i, 1) /= rs;
    }
    return Pi;
  }

  static void mix_cv(
    const Eigen::Vector2d & w, const Eigen::VectorXd & x_cv, const Eigen::VectorXd & x_ca,
    const Eigen::MatrixXd & P_cv, const Eigen::MatrixXd & P_ca, Eigen::VectorXd & x0,
    Eigen::MatrixXd & P0)
  {
    const Eigen::VectorXd * xs[2] = {&x_cv, &x_ca};
    const Eigen::MatrixXd * Ps[2] = {&P_cv, &P_ca};
    const double ref_yaw = (w[0] >= w[1]) ? x_cv[6] : x_ca[6];

    x0 = Eigen::VectorXd::Zero(kCvDim);
    for (int k = 0; k < kCvDim; ++k) {
      if (k != 6) {
        x0[k] = w[0] * x_cv[k] + w[1] * x_ca[k];
      } else {
        const double s = w[0] * wrap_to(x_cv[6], ref_yaw) + w[1] * wrap_to(x_ca[6], ref_yaw);
        x0[6] = std::atan2(std::sin(s), std::cos(s));
      }
    }

    P0 = Eigen::MatrixXd::Zero(kCvDim, kCvDim);
    for (int i = 0; i < 2; ++i) {
      if (w[i] <= 0.0) continue;
      Eigen::VectorXd d = xs[i]->head(kCvDim) - x0;
      d[6] = wrap_to((*xs[i])[6], x0[6]) - x0[6];
      P0 += w[i] * (Ps[i]->topLeftCorner(kCvDim, kCvDim) + d * d.transpose());
    }
    P0 = 0.5 * (P0 + P0.transpose());
  }

  void mix_ca(
    const Eigen::Vector2d & w, const Eigen::VectorXd & x_cv, const Eigen::VectorXd & x_ca,
    const Eigen::MatrixXd & P_cv, const Eigen::MatrixXd & P_ca, Eigen::VectorXd & x0,
    Eigen::MatrixXd & P0, double accel_retention) const
  {
    Eigen::VectorXd x_cv_aug = Eigen::VectorXd::Zero(kCaDim);
    x_cv_aug.head(kCvDim) = x_cv.head(kCvDim);
    x_cv_aug.tail(3) = accel_retention * x_ca.tail(3);

    Eigen::MatrixXd P_cv_aug = Eigen::MatrixXd::Zero(kCaDim, kCaDim);
    P_cv_aug.topLeftCorner(kCvDim, kCvDim) = P_cv.topLeftCorner(kCvDim, kCvDim);
    P_cv_aug(kAccStart + 0, kAccStart + 0) = p0_accel_;
    P_cv_aug(kAccStart + 1, kAccStart + 1) = p0_accel_;
    P_cv_aug(kAccStart + 2, kAccStart + 2) = std::min(p0_accel_, 0.5);

    const Eigen::VectorXd * xs[2] = {&x_cv_aug, &x_ca};
    const Eigen::MatrixXd * Ps[2] = {&P_cv_aug, &P_ca};
    const double ref_yaw = (w[0] >= w[1]) ? x_cv_aug[6] : x_ca[6];

    x0 = Eigen::VectorXd::Zero(kCaDim);
    for (int k = 0; k < kCaDim; ++k) {
      if (k != 6) {
        x0[k] = w[0] * x_cv_aug[k] + w[1] * x_ca_aug_helper(x_ca, k);
      } else {
        const double s = w[0] * wrap_to(x_cv_aug[6], ref_yaw) + w[1] * wrap_to(x_ca[6], ref_yaw);
        x0[6] = std::atan2(std::sin(s), std::cos(s));
      }
    }

    P0 = Eigen::MatrixXd::Zero(kCaDim, kCaDim);
    for (int i = 0; i < 2; ++i) {
      if (w[i] <= 0.0) continue;
      Eigen::VectorXd d = (*xs[i]) - x0;
      d[6] = wrap_to((*xs[i])[6], x0[6]) - x0[6];
      P0 += w[i] * ((*Ps[i]) + d * d.transpose());
    }
    P0 = 0.5 * (P0 + P0.transpose());
  }

  static double x_ca_aug_helper(const Eigen::VectorXd & x_ca, int k)
  {
    return (k < x_ca.size()) ? x_ca[k] : 0.0;
  }

  void combine(const Eigen::Vector2d & w)
  {
    Eigen::VectorXd x0;
    Eigen::MatrixXd P0;
    mix_ca(w, cv_.x, ca_.x, cv_.P, ca_.P, x0, P0, 0.0);
    x_ = x0;
    P_ = P0;
  }

  modules::math::ExtendedKalmanFilter cv_;
  modules::math::ExtendedKalmanFilter ca_;
  Eigen::Vector2d mu_{0.6, 0.4};
  Eigen::Vector2d c_{0.6, 0.4};

  double pi_cv_ = 0.95;
  double pi_ca_ = 0.92;
  double l_cv_ = 4.0;
  double l_ca_ = 6.6;
  double p0_accel_ = 25.0;
  double ca_tau_ = 0.5;
  double ca_tau_pred_ = 0.5;
  double huber_k_ = 3.0;
  double accel_retention_ = 0.0;
  bool has_predicted_ = false;
  Diagnostics diag_;
  Eigen::VectorXd x_;
  Eigen::MatrixXd P_;
};

}  // namespace auto_aim

#endif  // METHODS_MATH_IMM_FILTER_HPP
