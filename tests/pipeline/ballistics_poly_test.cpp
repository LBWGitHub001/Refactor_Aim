#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "methods/params/aim_params.hpp"
#include "methods/planner/aimer.hpp"
#include "methods/planner/ballistics_poly.hpp"
#include "methods/planner/trajectory.hpp"

namespace
{

int failures = 0;

void expect(bool cond, const char * msg)
{
  if (!cond) {
    std::fprintf(stderr, "FAIL: %s\n", msg);
    ++failures;
  }
}

constexpr double kRad2Deg = 57.29577951308232;

}  // namespace

int main()
{
  const std::string small_csv =
    std::string(AUTO_AIM_SOURCE_DIR) + "/assets/ballistic/small.csv";
  const std::string big_csv =
    std::string(AUTO_AIM_SOURCE_DIR) + "/assets/ballistic/big.csv";

  // 1. Load small.csv & compare against independent RK4 drag solver
  {
    tools::install_ballistics_model(nullptr);
    tools::BallisticsPoly small;
    std::string err;
    expect(small.load_csv(small_csv, &err), "load small.csv");
    expect(small.size() > 100, "small.csv row count > 100");
    expect(small.v_min() <= 13.0 && small.v_max() >= 29.0, "small.csv V range");

    struct Case
    {
      double v0, d, h;
    };
    const std::vector<Case> cases = {
      {18.0, 3.0, 0.0},
      {22.0, 5.0, 0.3},
      {25.0, 8.0, -0.5},
      {20.0, 6.0, 0.8},
    };
    for (const auto & c : cases) {
      double poly_pitch = 0.0, poly_t = 0.0;
      std::string note;
      expect(small.solve(c.v0, c.d, c.h, poly_pitch, poly_t, &note), "small poly solve");
      const tools::Trajectory rk4(c.v0, c.d, c.h, tools::kDragCoefficientSmall);
      expect(!rk4.unsolvable && !rk4.used_poly, "small rk4 reference solvable");
      const double dp = std::abs(poly_pitch - rk4.pitch);
      const double dt = std::abs(poly_t - rk4.fly_time);
      if (dp >= 0.01 || dt >= 0.02) {
        std::fprintf(
          stderr, "FAIL: small mismatch v=%.1f d=%.1f h=%.1f dp=%.5f rad dt=%.5f s\n", c.v0,
          c.d, c.h, dp, dt);
        ++failures;
      }
    }
    std::printf("[INFO] small.csv loaded (%zu rows, V=[%.2f, %.2f])\n", small.size(),
                small.v_min(), small.v_max());
  }

  // 2. Load big.csv & verify 16.5 m/s at 12 m is NOT clamped and matches RK4
  {
    tools::install_ballistics_model(nullptr);
    tools::BallisticsPoly big;
    std::string err;
    expect(big.load_csv(big_csv, &err), "load big.csv");
    expect(big.v_max() >= 16.5, "big.csv v_max >= 16.5");
    double pitch_rad = 0.0, t = 0.0;
    std::string note;
    expect(big.solve(16.5, 12.0, 0.0, pitch_rad, t, &note), "big poly solve(16.5, 12, 0)");
    expect(note.find("夹取") == std::string::npos, "big solve(16.5) not clamped");
    const tools::Trajectory rk4(16.5, 12.0, 0.0, tools::kDragCoefficientBig);
    expect(!rk4.unsolvable && !rk4.used_poly, "big rk4 reference solvable");
    const double diff_deg = std::abs((pitch_rad - rk4.pitch) * kRad2Deg);
    std::printf("[INFO] big.csv (16.5 m/s, 12 m): poly=%.3f deg, rk4=%.3f deg, diff=%.3f deg\n",
                pitch_rad * kRad2Deg, rk4.pitch * kRad2Deg, diff_deg);
    expect(diff_deg < 0.1, "big poly vs rk4 diff < 0.1 deg");
  }

  // 3. configure_ballistics respects custom x_range / y_range & fallback_k
  {
    tools::configure_ballistics("poly", small_csv, tools::kDragCoefficientSmall, {0.5, 10.0},
                                {-1.5, 1.5});
    const tools::Trajectory inside(22.0, 5.0, 0.2);
    expect(!inside.unsolvable && inside.used_poly, "inside custom range uses poly");

    const tools::Trajectory outside(22.0, 12.0, 0.0);
    expect(!outside.unsolvable && !outside.used_poly, "outside custom x_range falls back to RK4");

    const tools::Trajectory ref_rk4(22.0, 12.0, 0.0, tools::kDragCoefficientSmall);
    expect(std::abs(outside.pitch - ref_rk4.pitch) < 1e-6, "fallback uses configured fallback_k");

    // Range change alone should invalidate cached config signature
    tools::configure_ballistics("poly", small_csv, tools::kDragCoefficientSmall, {0.5, 15.0},
                                {-2.0, 2.0});
    const tools::Trajectory inside_expanded(22.0, 12.0, 0.0);
    expect(!inside_expanded.unsolvable && inside_expanded.used_poly,
           "expanded range reloads and uses poly");

    // Switch back to rk4 / analytical
    tools::configure_ballistics("rk4", "", 0.0);
    const tools::Trajectory no_drag(22.0, 5.0, 0.2);
    expect(!no_drag.unsolvable && !no_drag.used_poly, "rk4 mode disables poly");
    expect(tools::ballistics_model() == nullptr, "rk4 mode clears global model");
  }

  // 4. Aimer installs polynomial ballistics model from AimParams
  {
    tools::configure_ballistics("rk4", "", 0.0);
    expect(tools::ballistics_model() == nullptr, "model cleared before Aimer test");
    modules::AimParams aim_params{};
    aim_params.ballistics.model = "poly";
    aim_params.ballistics.csv = small_csv;
    aim_params.ballistics.x_range = {0.5, 15.0};
    aim_params.ballistics.y_range = {-2.0, 2.0};
    aim_params.ballistics.fallback_k = tools::kDragCoefficientSmall;
    auto_aim::Aimer aimer(aim_params);
    (void)aimer;
    const auto snap = tools::ballistics_snapshot();
    expect(snap.model != nullptr && !snap.model->empty(), "Aimer installs poly model");
    expect(std::abs(snap.fallback_k - tools::kDragCoefficientSmall) < 1e-9,
           "Aimer installs fallback_k");
    tools::configure_ballistics("rk4", "", 0.0);
  }

  if (failures == 0) {
    std::printf("ballistics_poly_test: ok\n");
    return 0;
  }
  std::fprintf(stderr, "ballistics_poly_test: %d failure(s)\n", failures);
  return 1;
}
