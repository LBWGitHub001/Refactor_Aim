#include <chrono>
#include <cstdio>
#include <string>

#include "apps/mpc_debug/application.hpp"
#include "modules/planner/plan_process.hpp"
#include "modules/target.hpp"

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

constexpr const char * kTestYaml = R"(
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
  q_xyz_acc_var: 100.0
  q_yaw_acc_var: 75.0
  r_yaw: 0.04
  r_pitch: 0.04
  r_dist_base: 0.015
  outpost:
    radius: 0.2765
    armor_num: 3
    p0: [1, 64, 1, 64, 1, 81, 0.4, 100, 1.0e-4, 0, 0]
  base:
    radius: 0.3205
    armor_num: 3
    p0: [1, 64, 1, 64, 1, 64, 0.4, 100, 1.0e-4, 0, 0]
  normal:
    radius: 0.2
    armor_num: 4
    p0: [1, 64, 1, 64, 1, 64, 0.4, 400, 1.0e-5, 1, 1]
R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1]
R_camera2gimbal: [0, 0, 1, -1, 0, 0, 0, -1, 0]
t_camera2gimbal: [0.18, 0.0, 0.09]
camera_matrix: [1800, 0, 720, 0, 1800, 540, 0, 0, 1]
distort_coeffs: [0, 0, 0, 0, 0]
yaw_offset: 0
pitch_offset: 0
fire_thresh: 0.05
decision_speed: 7
high_speed_delay_time: 0.04
low_speed_delay_time: 0.04
max_yaw_acc: 50
Q_yaw: [9e6, 0]
R_yaw: [1]
max_pitch_acc: 100
Q_pitch: [9e6, 0]
R_pitch: [1]
)";

}  // namespace

int main()
{
#ifdef AUTO_AIM_WITH_ALGO
  {
    auto_aim::Plan plan{};
    plan.yaw0 = 0.10;
    plan.pitch0 = -0.02;
    io::GimbalState gs{};
    gs.yaw = 0.10f;
    gs.pitch = 0.02f;
    expect(modules::command_fire(plan, gs, 0.05), "fire when hypot below thresh");
    gs.yaw = 0.40f;
    expect(!modules::command_fire(plan, gs, 0.05), "no fire when hypot above thresh");
  }
#endif

  {
    mpc_debug::Application app(kTestYaml);
    app.init();
    const std::string info = app.struct_info();
    expect(info.find("CameraDevice") != std::string::npos, "struct_info CameraDevice");
    expect(info.find("UartModule") != std::string::npos, "struct_info UartModule");
    expect(info.find("DetectorModule") != std::string::npos, "struct_info DetectorModule");
    expect(info.find("TrackerModule") != std::string::npos, "struct_info TrackerModule");
    expect(info.find("PlannerModule") != std::string::npos, "struct_info PlannerModule");
  }

  {
    mpc_debug::Application app(kTestYaml);
    app.init();
    modules::ImageFrame frame;
    frame.id = 7;
    frame.timestamp = std::chrono::steady_clock::now();
    app.camera.inject(frame);
    app.spin_once();
    const auto q_log = app.uart.q_log();
    expect(!q_log.empty(), "tracker queried q");
    if (!q_log.empty()) {
      expect(q_log.back() == frame.timestamp, "q(t) uses image timestamp");
    }
    expect(app.uart.sent_log().empty(), "empty target does not send");
  }

#ifdef AUTO_AIM_WITH_ALGO
  {
    mpc_debug::Application app(kTestYaml);
    app.init();
    io::GimbalState gs{};
    gs.bullet_speed = 22.0f;
    gs.yaw = 0.0f;
    gs.pitch = 0.0f;
    app.uart.inject_state(gs);

    modules::TrackFrame slot;
    slot.target = auto_aim::Target(3.0, 0.0, 0.2, 0.0);
    app.tracker.inject(std::move(slot));
    app.spin_once();
    // UART 排在规划前面，同一次 spin_once 先 run UART 再规划 send，再跑一拍才写出。
    app.spin_once();
    const auto sent = app.uart.sent_log();
    expect(!sent.empty(), "control true sends");
    if (!sent.empty()) {
      expect(sent.back().control, "sent control");
    }
  }
#endif

  if (failures == 0) {
    std::printf("standard_pipeline_test: ok\n");
    return 0;
  }
  std::fprintf(stderr, "standard_pipeline_test: %d failure(s)\n", failures);
  return 1;
}
