#ifndef MODULES_OMNIPERCEPTION_SENTRY_MODULE_HPP
#define MODULES_OMNIPERCEPTION_SENTRY_MODULE_HPP

#include <fmt/core.h>

#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "modules/frame_pipeline.hpp"
#include "modules/hardware/cboard.hpp"
#include "modules/hardware/usbcamera/usbcamera.hpp"
#include "modules/auto_aim/aimer.hpp"
#include "modules/auto_aim/kalman_markers.hpp"
#include "modules/auto_aim/shooter.hpp"
#include "modules/auto_aim/solver.hpp"
#include "modules/auto_aim/tracker.hpp"
#include "modules/detector/yolo.hpp"
#include "modules/omniperception/decider.hpp"
#include "modules/omniperception/perceptron.hpp"
#include "tools/img_tools.hpp"
#include <omniscope/omniscope.hpp>
#include "tools/yaml.hpp"
#include "tools/math_tools.hpp"

#include "modules/hardware/navigation.hpp"

namespace modules::perception
{
using namespace std::chrono_literals;

/// 运行时资源在启动阶段创建，导出结构时无需连接外设。
template <typename Parent>
struct SentryProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;

  struct State
  {
    io::Navigation & ros2;
    io::CBoard & cboard;
    io::USBCamera usbcam1, usbcam2, usbcam3, usbcam4;
    auto_aim::Solver solver;
    auto_aim::Tracker tracker;
    auto_aim::Aimer aimer;
    auto_aim::Shooter shooter;
    omniperception::Decider decider;
    omniperception::Perceptron perceptron;

    State(const std::string & path, io::CBoard & driver, io::Navigation & navigation)
    : ros2(navigation),
      cboard(driver),
      usbcam1("video0", path),
      usbcam2("video2", path),
      usbcam3("video4", path),
      usbcam4("video6", path),
      solver(path),
      tracker(path, solver),
      aimer(path),
      shooter(path),
      decider(path),
      perceptron(&usbcam1, &usbcam2, &usbcam3, &usbcam4, path)
    {
    }

    void apply(const modules::ArmorFrame & frame)
    {
      const auto timestamp = frame.image.timestamp;
      Eigen::Quaterniond q = cboard.imu_at(timestamp - 1ms);
      /// 自瞄核心逻辑
      solver.set_R_gimbal2world(q);

      Eigen::Vector3d gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

      auto armors = frame.armors;

      decider.get_invincible_armor(ros2.subscribe_enemy_status());

      decider.armor_filter(armors);

      decider.set_priority(armors);

      auto detection_queue = perceptron.get_detection_queue();

      decider.sort(detection_queue);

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
        command = aimer.aim(targets, timestamp, cboard.bullet_speed);
      }

      /// 发射逻辑
      command.shoot = shooter.shoot(command, aimer, targets, gimbal_pos);
      // command.shoot = false;

      cboard.send(command);

      /// ROS2通信
      Eigen::Vector4d target_info = decider.get_target_info(armors, targets);

      ros2.publish(target_info);
    }
  };

  std::unique_ptr<State> state;

  void apply(const modules::ArmorFrame & frame) { state->apply(frame); }

  void start(const std::string & path, io::CBoard & driver, io::Navigation & navigation)
  {
    state = std::make_unique<State>(path, driver, navigation);
  }
};

template <typename App>
using SentryModule =
  modules::InputStage<App, modules::ArmorFrame, modules::DetToTrack, SentryProcess>;

}  // namespace modules::perception

#endif  // MODULES_OMNIPERCEPTION_SENTRY_MODULE_HPP
