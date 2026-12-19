#pragma once

#include <fmt/core.h>

#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "modules/frame_pipeline.hpp"
#include "methods/target/target.hpp"
#include "Driver/command.hpp"
#include "Driver/usbcamera/usbcamera.hpp"
#include "methods/planner/aimer.hpp"
#include "methods/tracker/kalman_markers.hpp"
#include "methods/shooter/shooter.hpp"
#include "methods/tracker/solver/solver.hpp"
#include "methods/tracker/tracker.hpp"
#include "methods/detector/yolo.hpp"
#include "methods/omniperception/decider.hpp"
#include "methods/omniperception/perceptron.hpp"
#include "tools/img_tools.hpp"
#include <omniscope/omniscope.hpp>
#include "tools/yaml.hpp"
#include "tools/math_tools.hpp"

#include "Driver/navigation.hpp"

namespace modules::perception
{
using namespace std::chrono_literals;

/// 运行时资源在启动阶段创建，导出结构时无需连接外设。
template <typename Parent>
struct SentryProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  using typename tact::Process<Parent>::GlobalAccess;
  SerialSamples samples;
  tact::GlobalBus<auto_aim::TrackParams, TrackParamsTopic>::ReadOnly track;
  tact::GlobalBus<AimParams, AimParamsTopic>::ReadOnly aim;
  tact::GlobalBus<SentryParams, SentryParamsTopic>::ReadOnly sentry;
  tact::GlobalBus<auto_aim::DetectParams, DetectParamsTopic>::ReadOnly detect;
  void init() override
  {
    CREATE_GLOBAL_BUS(samples.gimbal);
    CREATE_GLOBAL_BUS(track);
    CREATE_GLOBAL_BUS(aim);
    CREATE_GLOBAL_BUS(sentry);
    CREATE_GLOBAL_BUS(detect);
#ifndef TACT_DUMP_NS
    state = std::make_unique<State>(*this);
#endif
  }

  struct State
  {
    std::unique_ptr<io::Navigation> ros2;
    SentryProcess & owner;
    io::USBCamera usbcam1, usbcam2, usbcam3, usbcam4;
    auto_aim::Solver solver;
    auto_aim::Tracker tracker;
    auto_aim::Aimer aimer;
    auto_aim::Shooter shooter;
    omniperception::Decider decider;
    omniperception::Perceptron perceptron;

    explicit State(SentryProcess & process)
    : ros2(io::make_navigation()),
      owner(process),
      usbcam1("video0", process.sentry.value().camera),
      usbcam2("video2", process.sentry.value().camera),
      usbcam3("video4", process.sentry.value().camera),
      usbcam4("video6", process.sentry.value().camera),
      solver(process.track.value()),
      tracker(process.track.value(), solver),
      aimer(process.aim.value()),
      shooter(process.aim.value()),
      decider(process.sentry.value(), process.detect.value()),
      perceptron(
        &usbcam1, &usbcam2, &usbcam3, &usbcam4, process.sentry.value(), process.detect.value())
    {
    }

    void apply(const modules::ArmorFrame & frame)
    {
      const auto timestamp = frame.image.timestamp;
      const auto gs = owner.samples.at(timestamp - 1ms);
      if (!gs) return;
      const auto q = gs->q;
      /// 自瞄核心逻辑
      solver.set_R_gimbal2world(q);

      Eigen::Vector3d gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

      auto armors = frame.armors;

      decider.get_invincible_armor(ros2->subscribe_enemy_status());

      decider.armor_filter(armors);

      decider.set_priority(armors);

      auto detection_queue = perceptron.get_detection_queue();

      decider.sort(detection_queue);

      auto_aim::Target::rank(armors);
      auto [switch_target, targets] = tracker.track(detection_queue, armors, timestamp);

      if (!targets.empty()) {
        omniscope::plot_markers(tools::viz::kalman_markers(targets.front()));
      }

      io::Command command{false, false, 0, 0};

      /// 全向感知逻辑
      if (tracker.state() == "switching") {
        command.control = switch_target.armors.empty() ? false : true;
        command.shoot = false;
        command.pitch = tools::limit_rad(switch_target.delta_pitch);
        command.yaw = tools::limit_rad(switch_target.delta_yaw + gimbal_pos[0]);
      }

      else if (tracker.state() == "lost") {
        command = decider.decide(detection_queue);
        command.yaw = tools::limit_rad(command.yaw + gimbal_pos[0]);
      }

      else {
        command = aimer.aim(targets, timestamp, gs->bullet_speed);
      }

      /// 发射逻辑
      command.shoot = shooter.shoot(command, aimer, targets, gimbal_pos);
      // command.shoot = false;

      owner.parent().send_command(command);

      /// ROS2通信
      Eigen::Vector4d target_info = decider.get_target_info(armors, targets);

      ros2->publish(target_info);
    }
  };

  std::unique_ptr<State> state;

  void apply(const modules::ArmorFrame & frame) { state->apply(frame); }
};
}  // namespace modules::perception
