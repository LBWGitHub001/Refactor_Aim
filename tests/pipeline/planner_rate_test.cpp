#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "devices/uart/uart_rx_device.hpp"
#include "methods/tracker/track_state.hpp"
#include "modules/params/parameters.hpp"
#include "modules/planner/planner.h"
#include "modules/tact.hpp"
#include "tact/component/application.hpp"
#include "tools/math_tools.hpp"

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

constexpr const char * kRateYaml = R"(
camera_name: hikrobot
exposure_ms: 4
gain: 10
vid_pid: "0000:0000"
com_port: "/dev/null"
yolo_name: none
device: CPU
min_confidence: 0.8
use_traditional: false
use_roi: false
roi:
  x: 0
  y: 0
  width: 1
  height: 1
threshold: 150
max_angle_error: 45
min_lightbar_ratio: 1.5
max_lightbar_ratio: 20
min_lightbar_length: 8
min_armor_ratio: 1
max_armor_ratio: 5
max_side_ratio: 1.5
max_rectangular_error: 25
enemy_color: blue
min_detect_count: 5
max_temp_lost_count: 15
outpost_max_temp_lost_count: 75
ekf:
  q_xyz_acc_var: 15.0
  q_yaw_acc_var: 48.0
  r_yaw: 3.0e-5
  r_pitch: 3.0e-5
  r_dist_base: 0.14
  outpost:
    radius: 0.2765
    armor_num: 3
    p0: [0.25, 16, 0.25, 16, 0.25, 16, 0.4, 100, 1.0e-4, 1.0e-4, 1.0e-4, 1.0e-4, 0, 0, 0]
  base:
    radius: 0.3205
    armor_num: 3
    p0: [0.25, 16, 0.25, 16, 0.25, 16, 0.4, 100, 1.0e-4, 1.0e-4, 1.0e-4, 1.0e-4, 0, 0, 0]
  normal:
    radius: 0.2
    armor_num: 4
    p0: [0.25, 16, 0.25, 16, 0.25, 16, 0.4, 100, 0.004, 0.004, 0.004, 0.004, 0.01, 0.01, 0.01]
R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1]
R_camera2gimbal: [0, 0, 1, -1, 0, 0, 0, -1, 0]
t_camera2gimbal: [0.18, 0.0, 0.09]
camera_matrix: [1800, 0, 720, 0, 1800, 540, 0, 0, 1]
distort_coeffs: [0, 0, 0, 0, 0]
yaw_offset: 0
pitch_offset: 0
decision_speed: 7
high_speed_delay_time: 0.04
low_speed_delay_time: 0.04
feeder_delay_time: 0.04
fire_thresh: 0.0035
fire_thresh_linear: 0.04
fire_dist_min: 0.5
fire_thresh_min: 0.003
fire_thresh_max: 0.06
max_yaw_acc: 50
Q_yaw: [9e6, 0]
R_yaw: [1]
max_pitch_acc: 100
Q_pitch: [9e6, 0]
R_pitch: [1]
control_send_hz: 200.0
mpc_solve_hz: 100.0
k_skip_enabled: true
lock_alpha_deg: 32.0
k_skip_w_u: 0.3
k_skip_w_wait: 0.25
k_skip_switch_penalty: 0.05
yaw_tol_linear: 0.0675
)";

/// 记录收到的命令列表，供频率和插值断言使用。
struct RecordingTxModule
: tact::Module<
    modules::Host, tact::Listen<"AimCommand">, tact::InPort<io::GimbalCommand, "AimCommand">>
{
  using Base = tact::Module<
    modules::Host, tact::Listen<"AimCommand">, tact::InPort<io::GimbalCommand, "AimCommand">>;

  explicit RecordingTxModule(modules::Host & parent) : Base(parent) {}

  void run() override
  {
    if (const auto * cmd = this->template get<"AimCommand">()) {
      std::lock_guard<std::mutex> lock(mu_);
      log_.push_back(*cmd);
    }
  }

  std::vector<io::GimbalCommand> take_log()
  {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<io::GimbalCommand> out;
    out.swap(log_);
    return out;
  }

private:
  std::mutex mu_;
  std::vector<io::GimbalCommand> log_;
};

/// 简化发射端，仅给 PlannerModule 喂 TrackFrame。
struct TrackFeederModule
: tact::Module<
    modules::Host, tact::SignalTrigger, tact::OutPort<modules::TrackFrame, "TrackedTarget">>
{
  using Base = tact::Module<
    modules::Host, tact::SignalTrigger, tact::OutPort<modules::TrackFrame, "TrackedTarget">>;

  explicit TrackFeederModule(modules::Host & parent) : Base(parent) {}

  void push(modules::TrackFrame frame)
  {
    std::lock_guard<std::mutex> lock(mu_);
    pending_ = std::move(frame);
    this->SignalTrigger::notify();
  }

  void run() override
  {
    modules::TrackFrame frame;
    {
      std::lock_guard<std::mutex> lock(mu_);
      frame = pending_;
    }
    this->template send<"TrackedTarget">(std::move(frame));
  }

private:
  std::mutex mu_;
  modules::TrackFrame pending_{};
};

/// 消费 AimDebug，满足单出单入拓扑。
struct DebugSinkModule
: tact::Module<modules::Host, tact::Listen<"AimDebug">, tact::InPort<modules::AimDebug, "AimDebug">>
{
  using Base = tact::Module<
    modules::Host, tact::Listen<"AimDebug">, tact::InPort<modules::AimDebug, "AimDebug">>;

  explicit DebugSinkModule(modules::Host & parent) : Base(parent) {}
  void run() override {}
};

using RateAppBase = tact::Application<
  modules::Parameters, modules::UartRxDevice, TrackFeederModule, modules::PlannerModule,
  RecordingTxModule, DebugSinkModule>;

struct RateApp : RateAppBase
{
  explicit RateApp(std::string yaml)
  : RateAppBase(tact::componentArgs<modules::Parameters>(std::move(yaml)))
  {
  }
};

}  // namespace

int main()
{
  // 1. Sub-tick interpolation & SLEW fire-gating check via PlanProcess directly
  {
    RateApp app(kRateYaml);
    app.init();
    auto & rx = app.getComponent<modules::UartRxDevice>();
    auto & planner_mod = app.getComponent<modules::PlannerModule>();

    expect(std::abs(planner_mod.send_rate_hz() - 200.0) < 1.0, "init applies control_send_hz=200");

    io::GimbalState gs{};
    gs.bullet_speed = 16.0f;
    gs.yaw = 0.0f;
    gs.pitch = 0.0f;
    rx.inject_state(gs);

    auto_aim::TrackState target(4.5, 12.0, 0.22, 0.0);
    // Warm up k-skip until we observe a SLEW tick (is_lock == false)
    bool saw_interp_change = false;
    bool saw_slew = false;
    for (int i = 0; i < 120; ++i) {
      target.predict(0.01);
      modules::TrackFrame tf;
      tf.target = target;
      const auto t0 = planner_mod.plan.apply(tf);
      if (t0.command.has_value() && !planner_mod.plan.cached_plan.is_lock) {
        saw_slew = true;
        expect(!t0.command->fire, "SLEW full tick does not fire");
      }
      // Run one sub-tick 5ms later (within 10ms mpc_period_s)
      planner_mod.plan.last_mpc_time =
        std::chrono::steady_clock::now() - std::chrono::milliseconds(5);
      const auto t1 = planner_mod.plan.apply(tf);
      if (t0.command.has_value() && t1.command.has_value()) {
        if (!planner_mod.plan.cached_plan.is_lock) {
          expect(!t1.command->fire, "SLEW sub-tick does not fire");
        }
        const double dy =
          std::abs(tools::limit_rad(static_cast<double>(t1.command->yaw - t0.command->yaw)));
        if (dy > 1e-4) {
          saw_interp_change = true;
        }
      }
      // Force next iteration back to full MPC
      planner_mod.plan.tick_idx = 0;
    }
    expect(saw_slew, "observed k-skip SLEW phase");
    expect(saw_interp_change, "sub-tick interpolates yaw between MPC solves");
  }

  // 2. Real threaded spin: 200Hz -> hot-reload 500Hz
  {
    RateApp app(kRateYaml);
    app.init();
    auto & params = app.getComponent<modules::Parameters>();
    auto & rx = app.getComponent<modules::UartRxDevice>();
    auto & feeder = app.getComponent<TrackFeederModule>();
    auto & planner_mod = app.getComponent<modules::PlannerModule>();
    auto & tx = app.getComponent<RecordingTxModule>();

    io::GimbalState gs{};
    gs.bullet_speed = 22.0f;
    gs.yaw = 0.0f;
    gs.pitch = 0.0f;
    rx.inject_state(gs);

    modules::TrackFrame tf;
    tf.target = auto_aim::TrackState(3.5, 1.0, 0.2, 0.0);

    std::thread spinner([&] { app.spin(); });
    feeder.push(tf);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const auto log_200 = tx.take_log();
    const double rate_200 = planner_mod.send_rate_hz();

    params.set("control_send_hz", 500.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // allow reload to take effect
    (void)tx.take_log();

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const auto log_500 = tx.take_log();
    const double rate_500 = planner_mod.send_rate_hz();

    app.request_stop();
    spinner.join();

    std::printf(
      "[INFO] planner_rate: setting %.1f Hz -> %zu cmds/200ms; setting %.1f Hz -> %zu cmds/200ms\n",
      rate_200, log_200.size(), rate_500, log_500.size());

    expect(std::abs(rate_200 - 200.0) < 1.0, "rate_200 reported accurately");
    expect(std::abs(rate_500 - 500.0) < 1.0, "rate_500 hot-reloaded accurately");
#ifdef __OPTIMIZE__
    expect(log_200.size() >= 24, "200Hz sends >= 24 cmds in 200ms (120Hz floor)");
    expect(log_500.size() >= 60, "500Hz sends >= 60 cmds in 200ms (300Hz floor)");
    expect(log_500.size() * 2 > log_200.size() * 3, "500Hz count > 1.5x 200Hz count");
#else
    expect(log_200.size() >= 10, "200Hz unoptimized sends >= 10 cmds in 200ms");
    expect(log_500.size() > log_200.size(), "500Hz unoptimized sends more than 200Hz");
#endif
  }

  if (failures == 0) {
    std::printf("planner_rate_test: ok\n");
    return 0;
  }
  std::fprintf(stderr, "planner_rate_test: %d failure(s)\n", failures);
  return 1;
}
