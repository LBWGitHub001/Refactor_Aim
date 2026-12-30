#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

#include "methods/params/planner_params.hpp"
#include "methods/planner/planner.hpp"
#include "methods/tracker/track_state.hpp"
#include "tools/math_tools.hpp"

namespace
{
auto_aim::PlannerParams make_test_params()
{
  auto_aim::PlannerParams p;
  p.yaw_offset = 0.0;
  p.pitch_offset = 0.0;
  p.fire_thresh = 0.0035;
  p.fire_thresh_linear = 0.050;
  p.fire_dist_min = 1.0;
  p.fire_thresh_min = 0.003;
  p.fire_thresh_max = 0.08;
  p.decision_speed = 7.0;
  p.high_speed_delay_time = 0.02;
  p.low_speed_delay_time = 0.04;
  p.feeder_delay_time = 0.0;
  p.max_yaw_acc = 50.0;
  p.max_pitch_acc = 100.0;
  p.Q_yaw = {5e5, 0.0};
  p.R_yaw = {1.0};
  p.Q_pitch = {9e6, 0.0};
  p.R_pitch = {1.0};
  p.k_skip_enabled = true;
  p.lock_alpha_rad = 32.0 / 57.3;
  p.k_skip_w_u = 0.3;
  p.k_skip_w_wait = 0.25;
  p.k_skip_switch_penalty = 0.05;
  p.yaw_tol_linear = 0.0675;
  p.ballistics.model = "rk4";
  return p;
}
}  // namespace

int main()
{
  const auto params = make_test_params();

  // 1. 低速工况 (2 rad/s, 4.5 m) -> 保持 k = 1 且无 NaN
  {
    auto_aim::Planner planner(params);
    auto_aim::TrackState target(4.5, 2.0, 0.22, 0.0);
    auto_aim::Plan last{};
    for (int i = 0; i < 120; ++i) {
      target.predict(0.01);
      last = planner.plan(target, 22.0);
      assert(last.control);
      assert(std::isfinite(last.yaw) && std::isfinite(last.yaw_acc));
    }
    assert(last.k_skip == 1);
    std::cout << "[PASS] low speed (2 rad/s): k_skip=" << last.k_skip << std::endl;
  }

  // 2. 高速工况 (12 rad/s, 4.5 m) -> k >= 2, SLEW 与 yaw0 明显分离且不误击发, 耗时达标
  {
    auto_aim::Planner planner(params);
    auto_aim::TrackState target(4.5, 12.0, 0.22, 0.0);
    int max_k = 1;
    int slew_cnt = 0;
    double max_slew_sep = 0.0;
    double max_acc = 0.0;
    double total_ms = 0.0;
    double peak_ms = 0.0;

    for (int i = 0; i < 250; ++i) {
      target.predict(0.01);
      const auto t0 = std::chrono::steady_clock::now();
      const auto p = planner.plan(target, 16.0);
      const double dt_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      assert(p.control);
      assert(std::isfinite(p.yaw) && std::isfinite(p.yaw_acc));

      if (i >= 80) {
        total_ms += dt_ms;
        peak_ms = std::max(peak_ms, dt_ms);
        max_k = std::max(max_k, p.k_skip);
        max_acc = std::max(max_acc, static_cast<double>(std::abs(p.yaw_acc)));
        if (!p.is_lock) {
          slew_cnt++;
          assert(!p.fire);
          max_slew_sep = std::max(max_slew_sep, std::abs(tools::limit_rad(p.yaw - p.yaw0)));
        }
      }
    }
    const double avg_ms = total_ms / 170.0;
    std::cout << "[PASS] high speed (12 rad/s): max_k=" << max_k << ", slew_cnt=" << slew_cnt
              << ", max_slew_sep=" << max_slew_sep << " rad, max_acc=" << max_acc
              << " rad/s^2, avg_ms=" << avg_ms << " ms, peak_ms=" << peak_ms << " ms" << std::endl;
    assert(max_k >= 2);
    assert(slew_cnt > 10);
    assert(max_slew_sep > 0.015);
    assert(avg_ms < 2.0);
    assert(peak_ms < 8.0);
  }

  // 3. 反转保护 (+12 -> -12 rad/s)
  {
    auto_aim::Planner planner(params);
    auto_aim::TrackState target_pos(4.5, 12.0, 0.22, 0.0);
    for (int i = 0; i < 100; ++i) {
      target_pos.predict(0.01);
      const auto p = planner.plan(target_pos, 16.0);
      assert(p.control);
    }
    auto_aim::TrackState target_neg(4.5, -12.0, 0.22, 0.0);
    for (int i = 0; i < 100; ++i) {
      target_neg.predict(0.01);
      const auto p = planner.plan(target_neg, 16.0);
      assert(p.control && std::isfinite(p.yaw));
    }
    std::cout << "[PASS] reversal (+12 -> -12 rad/s) handled cleanly" << std::endl;
  }

  // 4. 低速平滑性与零抖动回归测试 (2.2 rad/s, 3.3 m)
  {
    auto_aim::Planner planner(params);
    auto_aim::TrackState target(3.3, 2.2, 0.22, 0.0);
    auto_aim::Plan prev{};
    bool has_prev = false;
    double max_dv_lock = 0.0;
    double max_yaw_err_lock = 0.0;
    int lock_cnt = 0;
    int last_shot_seq = 0;

    for (int i = 0; i < 200; ++i) {
      target.predict(0.01);
      const auto p = planner.plan(target, 22.0);
      if (
        !p.control || !std::isfinite(p.yaw) || !std::isfinite(p.yaw_vel) ||
        !std::isfinite(p.yaw_acc)) {
        std::cerr << "[FAIL] low speed invalid output at i=" << i << std::endl;
        return 1;
      }
      if (i >= 20) {
        if (p.k_skip != 1 || p.shot_seq != 0) {
          std::cerr << "[FAIL] low speed expected k_skip=1, shot_seq=0 at i=" << i
                    << " got k_skip=" << p.k_skip << ", shot_seq=" << p.shot_seq << std::endl;
          return 1;
        }
        if (has_prev && p.is_lock && prev.is_lock) {
          const double dv = std::abs(p.yaw_vel - prev.yaw_vel);
          const double ye = std::abs(tools::limit_rad(p.yaw - p.yaw0));
          max_dv_lock = std::max(max_dv_lock, dv);
          max_yaw_err_lock = std::max(max_yaw_err_lock, ye);
          lock_cnt++;
        }
        last_shot_seq = p.shot_seq;
      }
      prev = p;
      has_prev = true;
    }
    std::cout << "[PASS] low speed smoothness (2.2 rad/s): shot_seq=" << last_shot_seq
              << ", lock_cnt=" << lock_cnt << ", max_dv_lock=" << max_dv_lock << " rad/s"
              << ", max_yaw_err_lock=" << max_yaw_err_lock << " rad" << std::endl;
    if (lock_cnt < 100 || max_dv_lock >= 0.05 || max_yaw_err_lock >= 0.005) {
      std::cerr << "[FAIL] low speed locked-plate smoothness exceeded threshold!" << std::endl;
      return 1;
    }
  }

  // 5. 中速 k_skip_active 回归测试 (5.5 rad/s, 4.0 m) -> 不得每帧触发 shot_seq 冷启动抖动
  {
    auto_aim::Planner planner(params);
    auto_aim::TrackState target(4.0, 5.5, 0.22, 0.0);
    int last_shot_seq = 0;
    double total_ms = 0.0;
    for (int i = 0; i < 200; ++i) {
      target.predict(0.01);
      const auto t0 = std::chrono::steady_clock::now();
      const auto p = planner.plan(target, 22.0);
      const double dt_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      if (!p.control || !std::isfinite(p.yaw) || !std::isfinite(p.yaw_acc)) {
        std::cerr << "[FAIL] mid speed invalid output at i=" << i << std::endl;
        return 1;
      }
      total_ms += dt_ms;
      last_shot_seq = p.shot_seq;
    }
    const double avg_ms = total_ms / 200.0;
    std::cout << "[PASS] mid speed (5.5 rad/s): shot_seq=" << last_shot_seq
              << ", avg_ms=" << avg_ms << " ms" << std::endl;
    if (last_shot_seq > 15 || avg_ms >= 2.0) {
      std::cerr << "[FAIL] mid speed thrashing or slow: shot_seq=" << last_shot_seq
                << ", avg_ms=" << avg_ms << std::endl;
      return 1;
    }
  }

  // 6. 异步 base_dt 锯齿抖动下的低速切板平滑性回归测试 (2.2 rad/s, 3.3 m)
  {
    auto_aim::Planner planner(params);
    auto_aim::TrackState target(3.3, 2.2, 0.22, 0.0);
    std::vector<double> acc_hist;
    acc_hist.reserve(200);
    for (int i = 0; i < 200; ++i) {
      target.predict(0.01);
      const double base_dt = 0.041 + 0.004 * (i % 4);
      const auto p = planner.plan_at(target, base_dt, 22.0);
      if (!p.control || !std::isfinite(p.yaw) || !std::isfinite(p.yaw_acc)) {
        std::cerr << "[FAIL] async base_dt invalid output at i=" << i << std::endl;
        return 1;
      }
      if (i >= 20) {
        acc_hist.push_back(static_cast<double>(p.yaw_acc));
      }
    }
    double max_da = 0.0;
    double sum_da = 0.0;
    double sum_da2 = 0.0;
    const size_t n_da = (acc_hist.size() > 1) ? (acc_hist.size() - 1) : 0;
    for (size_t i = 0; i < n_da; ++i) {
      const double da = acc_hist[i + 1] - acc_hist[i];
      max_da = std::max(max_da, std::abs(da));
      sum_da += da;
      sum_da2 += da * da;
    }
    const double mean_da = (n_da > 0) ? (sum_da / static_cast<double>(n_da)) : 0.0;
    const double var_da =
      (n_da > 0) ? std::max(0.0, sum_da2 / static_cast<double>(n_da) - mean_da * mean_da) : 0.0;
    const double std_da = std::sqrt(var_da);
    std::cout << "[PASS] async base_dt switch smoothness (2.2 rad/s): max_da=" << max_da
              << " rad/s^2, std_da=" << std_da << " rad/s^2" << std::endl;
    if (max_da >= 15.0 || std_da >= 4.0) {
      std::cerr << "[FAIL] async base_dt acceleration hammering: max_da=" << max_da
                << ", std_da=" << std_da << std::endl;
      return 1;
    }
  }

  std::cout << "ALL planner_kskip_test PASSED!" << std::endl;
  return 0;
}
