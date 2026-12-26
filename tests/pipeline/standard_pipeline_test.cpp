#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

#include "apps/auto_aim/application.hpp"
#include "methods/tracker/track_state.hpp"
#include "modules/params/parameters.hpp"
#include "modules/planner/plan/process.hpp"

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
    p0: [1, 64, 1.0, 1, 64, 1.0, 1, 81, 1.0, 0.4, 100, 1.0e-4, 0, 0]
  base:
    radius: 0.3205
    armor_num: 3
    p0: [1, 64, 1.0, 1, 64, 1.0, 1, 64, 1.0, 0.4, 100, 1.0e-4, 0, 0]
  normal:
    radius: 0.2
    armor_num: 4
    p0: [1, 64, 1.0, 1, 64, 1.0, 1, 64, 1.0, 0.4, 400, 0.1, 0.1, 0.1, 0.1, 1.0, 1.0, 1.0]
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

io::GimbalState make_gs(float yaw, float pitch, const Eigen::Quaterniond & q)
{
  io::GimbalState gs;
  gs.yaw = yaw;
  gs.pitch = pitch;
  gs.q = q;
  return gs;
}

using IndependentBase = tact::Application<
  modules::Parameters, modules::CameraDevice, modules::UartRxDevice, modules::UartTxModule,
  modules::ArmorDetector, modules::ArmorTracker, modules::PlannerModule>;

/// 两套自动装配各自持有 GSM，验证模块不依赖应用成员布局。
struct IndependentAssembly : IndependentBase
{
  IndependentAssembly()
  : IndependentBase(tact::componentArgs<modules::Parameters>(std::string(kTestYaml)))
  {
  }
};

}  // namespace

int main()
{
  {
    IndependentAssembly first;
    IndependentAssembly second;
    first.init();
    second.init();
    const auto now = std::chrono::steady_clock::now();
    const auto stamp = modules::to_ts(now);
    first.getComponent<modules::UartRxDevice>().inject_state(
      make_gs(0.1f, 0.2f, Eigen::Quaterniond::Identity()), now);
    expect(
      first.getComponent<modules::ArmorTracker>().process.samples.gimbal.at(stamp).has_value(),
      "tracker reads injected state");
    expect(
      first.getComponent<modules::PlannerModule>().plan.samples.gimbal.at(stamp).has_value(),
      "planner reads injected state");
    expect(
      !second.getComponent<modules::ArmorTracker>().process.samples.gimbal.at(stamp).has_value(),
      "tracker state is isolated");
    expect(
      !second.getComponent<modules::PlannerModule>().plan.samples.gimbal.at(stamp).has_value(),
      "planner state is isolated");
  }
#ifdef AUTO_AIM_WITH_ALGO
  {
    auto_aim::Plan plan{};
    plan.control = true;
    plan.fire = true;
    plan.target_yaw = 0.10f;
    plan.target_pitch = -0.02f;
    io::GimbalState gs{};
    gs.yaw = 0.10f;
    gs.pitch = 0.02f;
    expect(modules::command_fire(plan, gs, 0.05), "fire when hypot below thresh");
    plan.fire = false;
    expect(!modules::command_fire(plan, gs, 0.05), "no fire when plan.fire is false");
    plan.fire = true;
    gs.yaw = 0.40f;
    expect(!modules::command_fire(plan, gs, 0.05), "no fire when hypot above thresh");
  }
#endif

  {
    auto_aim::Application app(kTestYaml);
    app.init();
    const std::string info = app.struct_info();
    expect(info.find("CameraDevice") != std::string::npos, "struct_info CameraDevice");
    expect(info.find("UartTxModule") != std::string::npos, "struct_info UartTxModule");
    expect(info.find("UartRxDevice") != std::string::npos, "struct_info UartRxDevice");
    expect(info.find("ArmorDetector") != std::string::npos, "struct_info ArmorDetector");
    expect(info.find("ArmorTracker") != std::string::npos, "struct_info ArmorTracker");
    expect(info.find("PlannerModule") != std::string::npos, "struct_info PlannerModule");
    expect(info.find("DebugVizModule") != std::string::npos, "struct_info DebugVizModule");
  }

  {
    auto_aim::Application app(kTestYaml);
    app.init();
    const auto t0 = std::chrono::steady_clock::now();
    const auto t1 = t0 + std::chrono::milliseconds(10);
    const auto t_mid = t0 + std::chrono::milliseconds(5);
    const Eigen::Quaterniond q0 = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond q1 =
      Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()) * Eigen::Quaterniond::Identity();
    auto & uart_rx = app.getComponent<modules::UartRxDevice>();
    auto & tracker = app.getComponent<modules::ArmorTracker>();
    uart_rx.gimbal_bus.put(modules::to_ts(t0), make_gs(0.0f, 0.0f, q0));
    uart_rx.gimbal_bus.put(modules::to_ts(t1), make_gs(0.2f, 0.1f, q1));

    const auto mid = uart_rx.gimbal_bus.at(modules::to_ts(t_mid));
    expect(mid.has_value() && mid->get() != nullptr, "gimbal mid interpolate");
    if (mid.has_value() && mid->get() != nullptr) {
      expect(std::abs(mid->get()->yaw - 0.1f) < 1e-5f, "gimbal yaw lerp");
      expect(std::abs(mid->get()->pitch - 0.05f) < 1e-5f, "gimbal pitch lerp");
      const Eigen::Quaterniond q_exp = q0.slerp(0.5, q1).normalized();
      expect(mid->get()->q.angularDistance(q_exp) < 1e-6, "gimbal q slerp");
    }

    const auto early =
      uart_rx.gimbal_bus.at(modules::to_ts(t0 - std::chrono::milliseconds(5)));
    expect(early.has_value() && early->get() != nullptr, "gimbal clamp early");
    if (early.has_value() && early->get() != nullptr) {
      expect(early->get()->yaw == 0.0f, "gimbal clamp early yaw");
    }
    const auto late = uart_rx.gimbal_bus.at(modules::to_ts(t1 + std::chrono::milliseconds(5)));
    expect(late.has_value() && late->get() != nullptr, "gimbal clamp late");
    if (late.has_value() && late->get() != nullptr) {
      expect(late->get()->yaw == 0.2f, "gimbal clamp late yaw");
    }

    io::ChassisState c0{};
    c0.acc_x = 0.0f;
    c0.acc_y = 1.0f;
    c0.acc_z = 2.0f;
    io::ChassisState c1{};
    c1.acc_x = 2.0f;
    c1.acc_y = 3.0f;
    c1.acc_z = 4.0f;
    uart_rx.chassis_bus.put(modules::to_ts(t0), c0);
    uart_rx.chassis_bus.put(modules::to_ts(t1), c1);
    const auto cmid = uart_rx.chassis_bus.at(modules::to_ts(t_mid));
    expect(cmid.has_value() && cmid->get() != nullptr, "chassis mid interpolate");
    if (cmid.has_value() && cmid->get() != nullptr) {
      expect(std::abs(cmid->get()->acc_x - 1.0f) < 1e-5f, "chassis acc_x lerp");
      expect(std::abs(cmid->get()->acc_y - 2.0f) < 1e-5f, "chassis acc_y lerp");
      expect(std::abs(cmid->get()->acc_z - 3.0f) < 1e-5f, "chassis acc_z lerp");
    }

    modules::ImageFrame frame;
    frame.id = 7;
    frame.timestamp = t_mid;
    app.getComponent<modules::CameraDevice>().inject(frame);
    app.spin_once();
    expect(tracker.last_q_time == t_mid, "q(t) uses image timestamp");
    if (mid.has_value() && mid->get() != nullptr) {
      expect(tracker.last_q.angularDistance(mid->get()->q) < 1e-6, "tracker uses interpolated q");
    }
    expect(app.getComponent<modules::UartTxModule>().sent_log().empty(), "empty target does not send");
  }

  {
    auto_aim::Application app(kTestYaml);
    app.init();
    const auto t_mid = std::chrono::steady_clock::now();
    const Eigen::Quaterniond q_non_id =
      Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitZ()) * Eigen::Quaterniond::Identity();
    app.getComponent<modules::UartRxDevice>().inject_state(make_gs(0.25f, 0.0f, q_non_id), t_mid);

    cv::Mat src(480, 640, CV_8UC3, cv::Scalar(10, 20, 30));
    modules::ImageFrame frame;
    frame.img = src;
    frame.timestamp = t_mid;
    frame.id = 11;
    app.getComponent<modules::CameraDevice>().inject(frame);
    app.spin_once();

    auto & debug_viz = app.getComponent<modules::DebugVizModule>();
    expect(debug_viz.render.last_drawn_frame_id_ == 11, "debug_viz draws frame 11");
    expect(debug_viz.render.drawn_count_ == 1, "debug_viz drawn_count == 1");
    expect(debug_viz.render.viz_drop_count_ == 0, "debug_viz viz_drop_count == 0");
    expect(
      src.at<cv::Vec3b>(0, 0) == cv::Vec3b(10, 20, 30), "debug_viz does not mutate original image");

    debug_viz.spin_once();
    expect(debug_viz.render.drawn_count_ == 1, "debug_viz deduplicates unchanged frame");
    expect(debug_viz.render.viz_drop_count_ == 0, "debug_viz no drop on dedup");

    modules::ImageFrame empty_frame;
    empty_frame.timestamp = t_mid + std::chrono::milliseconds(10);
    empty_frame.id = 12;
    app.getComponent<modules::CameraDevice>().inject(empty_frame);
    app.spin_once();
    expect(debug_viz.render.viz_drop_count_ == 1, "debug_viz counts empty frame drop");

    debug_viz.spin_once();
    expect(debug_viz.render.viz_drop_count_ == 1, "debug_viz does not double-count same drop");
  }

#ifdef AUTO_AIM_WITH_ALGO
  {
    auto_aim::Application app(kTestYaml);
    app.init();
    io::GimbalState gs{};
    gs.bullet_speed = 22.0f;
    gs.yaw = 0.0f;
    gs.pitch = 0.0f;
    app.getComponent<modules::UartRxDevice>().inject_state(gs);

    modules::TrackFrame slot;
    slot.target = auto_aim::TrackState(3.0, 0.0, 0.2, 0.0);
    app.getComponent<modules::ArmorTracker>().inject(std::move(slot));
    app.spin_once();
    app.spin_once();
    const auto sent = app.getComponent<modules::UartTxModule>().sent_log();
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
