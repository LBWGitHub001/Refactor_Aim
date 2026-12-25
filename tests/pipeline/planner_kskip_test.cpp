#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>

#include "methods/planner/ballistics_poly.hpp"
#include "methods/planner/planner.hpp"
#include "methods/planner/trajectory.hpp"
#include "modules/params/assemble.hpp"
#include "modules/params/param_table.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

int main()
{
  const std::string cfg_path = std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml";
  const auto yaml = tools::load(cfg_path);
  const auto table = modules::ParamTable::from_yaml(yaml);
  const auto params = modules::assemble_planner(table);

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

  // 2. 高速工况 (12 rad/s, 4.5 m) -> k >= 2, SLEW 与 yaw0 分离且不误击发, 耗时达标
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
#ifdef __OPTIMIZE__
    if (!(avg_ms < 2.0 && peak_ms < 8.0)) {
      std::cerr << "[FAIL] optimized latency exceeded: avg_ms=" << avg_ms
                << " ms, peak_ms=" << peak_ms << " ms" << std::endl;
      return 1;
    }
#else
    std::cout << "[INFO] unoptimized build: skipping <2ms/<8ms latency gate" << std::endl;
#endif
  }

  // 3. 反转保护 (+12 -> -12 rad/s)
  {
    auto_aim::Planner planner(params);
    auto_aim::TrackState target_pos(4.5, 12.0, 0.22, 0.0);
    for (int i = 0; i < 100; ++i) {
      target_pos.predict(0.01);
      auto p = planner.plan(target_pos, 16.0);
      assert(p.control);
    }
    auto_aim::TrackState target_neg(4.5, -12.0, 0.22, 0.0);
    for (int i = 0; i < 100; ++i) {
      target_neg.predict(0.01);
      auto p = planner.plan(target_neg, 16.0);
      assert(p.control && std::isfinite(p.yaw));
    }
    std::cout << "[PASS] reversal (+12 -> -12 rad/s) handled cleanly" << std::endl;
  }

  // 4. Regression: feeder_delay_time shifts fly_time/hit_dt
  {
    auto p0 = params;
    p0.feeder_delay_time = 0.0;
    auto p4 = params;
    p4.feeder_delay_time = 0.04;
    auto_aim::Planner pl0(p0);
    auto_aim::Planner pl4(p4);
    auto_aim::TrackState target(4.0, 0.0, 0.22, 0.0);
    const auto r0 = pl0.plan_at(target, 0.04, 22.0);
    const auto r4 = pl4.plan_at(target, 0.04, 22.0);
    assert(r0.control && r4.control);
    assert(std::abs((r4.fly_time - r0.fly_time) - 0.04) < 5e-3);
    assert(std::abs((r4.hit_dt - r0.hit_dt) - 0.04) < 5e-3);
    std::cout << "[PASS] feeder_delay_time shifts fly_time/hit_dt by ~40ms" << std::endl;
  }

  // 5. Regression: plan_yaw0 stays on locked k-skip plate and respects reset_k_skip()
  {
    auto_aim::Planner planner(params);
    auto_aim::TrackState target(4.5, 12.0, 0.22, 0.0);
    for (int i = 0; i < 120; ++i) {
      target.predict(0.01);
      planner.plan(target, 16.0);
    }
    const auto locked = planner.locked_plate_id();
    const auto yaw0_locked = planner.plan_yaw0_at(target, 0.04, 16.0);
    assert(yaw0_locked.has_value());
    planner.reset_k_skip();
    assert(!planner.locked_plate_id().has_value());
    const auto yaw0_unlocked = planner.plan_yaw0_at(target, 0.04, 16.0);
    assert(yaw0_unlocked.has_value());
    if (locked.has_value()) {
      std::cout << "[PASS] plan_yaw0 locked_plate=" << *locked << " reset cleared" << std::endl;
    } else {
      std::cout << "[PASS] plan_yaw0 reset cleared cleanly" << std::endl;
    }
  }

  // 6. Regression: tiny lock_alpha_rad (empty s_idx) does not crash / OOB
  {
    auto p_tiny = params;
    p_tiny.lock_alpha_rad = 1e-6;
    auto_aim::Planner planner(p_tiny);
    auto_aim::TrackState target(4.5, 12.0, 0.22, 0.0);
    for (int i = 0; i < 80; ++i) {
      target.predict(0.01);
      const auto p = planner.plan(target, 16.0);
      assert(p.control && std::isfinite(p.yaw) && std::isfinite(p.pitch));
    }
    std::cout << "[PASS] empty s_idx fallback (tiny lock_alpha_rad) safe" << std::endl;
  }

  // 7. Regression: can_fire enforces is_lock && fire_mpc and target_pitch + gs.pitch sign
  {
    auto_aim::Planner planner(params);
    auto_aim::Plan plan{};
    plan.control = true;
    plan.fire = true;
    plan.dist = 3.0;
    plan.target_yaw = 0.20f;
    plan.target_pitch = -0.05f;  // 向上为负
    assert(planner.can_fire(plan, 0.20, 0.05));    // gs.pitch 向上为正 -> 0.05 + (-0.05) = 0
    assert(!planner.can_fire(plan, 0.20, -0.05));  // 反号不应开火
    plan.fire = false;
    assert(!planner.can_fire(plan, 0.20, 0.05));   // is_lock/fire_mpc 门控
    std::cout << "[PASS] can_fire sign convention & lock gating" << std::endl;
  }

  // 8. plan_aim_now / plan_aim_at return finite (yaw0, pitch0, dist) and honor locked plate
  {
    auto_aim::Planner planner(params);
    auto_aim::TrackState target(4.5, 12.0, 0.22, 0.0);
    for (int i = 0; i < 120; ++i) {
      target.predict(0.01);
      planner.plan(target, 16.0);
    }
    const auto sample_at = planner.plan_aim_at(target, 0.04, 16.0);
    const auto sample_now = planner.plan_aim_now(target, 16.0);
    assert(sample_at.has_value() && sample_now.has_value());
    assert(
      std::isfinite(sample_at->yaw0) && std::isfinite(sample_at->pitch0) &&
      std::isfinite(sample_at->dist) && sample_at->dist > 0.5);
    assert(
      std::isfinite(sample_now->yaw0) && std::isfinite(sample_now->pitch0) &&
      std::isfinite(sample_now->dist) && sample_now->dist > 0.5);
    planner.reset_k_skip();
    const auto unlocked = planner.plan_aim_at(target, 0.04, 16.0);
    assert(unlocked.has_value() && std::isfinite(unlocked->yaw0));
    std::cout << "[PASS] plan_aim_now/plan_aim_at finite & reset honored" << std::endl;
  }

  // 9. Planner::interpolate_plan handles dt=0, mid-interval, ±pi wrap, and pitch sign
  {
    auto_aim::Plan base{};
    base.control = true;
    base.interp_count = 3;
    base.traj_yaw = {3.10f, -3.10f, -3.00f};  // crosses +pi/-pi (+0.083185 rad step)
    base.traj_yaw_vel = {1.0f, 2.0f, 3.0f};
    base.traj_yaw_acc = {10.0f, 20.0f, 30.0f};
    base.traj_pitch = {0.10f, 0.20f, 0.30f};  // upward positive
    base.traj_pitch_vel = {0.5f, 1.5f, 2.5f};
    base.traj_pitch_acc = {5.0f, 6.0f, 7.0f};
    base.yaw = 0.0f;
    base.pitch = 0.0f;

    const auto p0 = auto_aim::Planner::interpolate_plan(base, 0.0);
    assert(p0.yaw == base.yaw && p0.pitch == base.pitch);

    const auto pm = auto_aim::Planner::interpolate_plan(base, 0.005);  // mid [0, 1]
    const double wrap_delta = tools::limit_rad(-3.10 - 3.10);
    const double expected_yaw = tools::limit_rad(3.10 + 0.5 * wrap_delta);
    assert(std::abs(tools::limit_rad(pm.yaw - expected_yaw)) < 1e-4);
    assert(std::abs(pm.yaw_vel - 1.5f) < 1e-4f);
    assert(std::abs(pm.yaw_acc - 10.0f) < 1e-4f);  // ZOH
    assert(std::abs(pm.pitch - 0.15f) < 1e-4f);
    assert(std::abs(pm.pitch_vel - 1.0f) < 1e-4f);
    assert(std::abs(pm.pitch_acc - 5.0f) < 1e-4f);  // ZOH

    const auto p_end = auto_aim::Planner::interpolate_plan(base, 0.1);  // clamped to [1, 2] end
    assert(std::abs(tools::limit_rad(p_end.yaw - (-3.00))) < 1e-4);
    assert(std::abs(p_end.pitch - 0.30f) < 1e-4f);
    std::cout << "[PASS] interpolate_plan wrap-around, ZOH acc & clamping" << std::endl;
  }

  // 10. Planner runs with ballistics_model="poly" loaded from sentry.yaml
  {
    assert(params.ballistics.model == "poly");
    assert(!params.ballistics.csv.empty());
    auto_aim::Planner planner(params);
    assert(tools::ballistics_model() != nullptr);
    const tools::Trajectory tj(22.0, 4.0, 0.2);
    assert(!tj.unsolvable && tj.used_poly);
    auto_aim::TrackState target(4.0, 5.0, 0.22, 0.0);
    const auto p = planner.plan_at(target, 0.04, 22.0);
    assert(p.control && std::isfinite(p.pitch) && std::isfinite(p.fly_time));
    std::cout << "[PASS] planner runs with poly ballistics from sentry.yaml" << std::endl;
  }

  std::cout << "ALL planner_kskip_test PASSED!" << std::endl;
  return 0;
}
