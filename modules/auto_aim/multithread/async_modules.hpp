#ifndef MODULES_AUTO_AIM_MULTITHREAD_ASYNC_MODULES_HPP
#define MODULES_AUTO_AIM_MULTITHREAD_ASYNC_MODULES_HPP

#include <fmt/core.h>

#include <chrono>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include "modules/frame_pipeline.hpp"
#include "modules/target/target.hpp"
#include "Driver/command.hpp"
#include "modules/auto_aim/aimer.hpp"
#include "modules/tracker/kalman_markers.hpp"
#include "modules/auto_aim/multithread/commandgener.hpp"
#include "modules/auto_aim/multithread/mt_detector.hpp"
#include "modules/auto_aim/shooter.hpp"
#include "modules/auto_aim/solver.hpp"
#include "modules/auto_aim/tracker.hpp"
#include "modules/detector/yolo.hpp"
#include "tools/img_tools.hpp"
#include <omniscope/omniscope.hpp>
#include "tools/yaml.hpp"
#include "tools/math_tools.hpp"

namespace modules::async_aim
{
using namespace std::chrono_literals;

using Detector = auto_aim::multithread::MultiThreadDetector;
struct Submitted
{
};

template <typename Parent>
struct InferenceProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  std::unique_ptr<Detector> detector;

  Detector & open(const std::string & path)
  {
    detector = std::make_unique<Detector>(path, true);
    return *detector;
  }

  Detector::Slot apply(const modules::ImageFrame & frame)
  {
    return detector->submit(frame.img, frame.timestamp);
  }
};

/// 在采集与后处理之间传递独立推理请求，允许下一帧并发提交。
template <typename App>
struct Submission
: tact::Module<
    App, tact::InputTrigger<modules::CamToDet>,
    tact::InPort<modules::ImageFrame, modules::CamToDet>, tact::OutPort<Detector::Slot, Submitted>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<modules::CamToDet>,
    tact::InPort<modules::ImageFrame, modules::CamToDet>, tact::OutPort<Detector::Slot, Submitted>>;
  explicit Submission(App & app) : Base(app), inference(*this) {}
  InferenceProcess<Submission> inference;
  using typename Base::Port;

  Detector & start(const std::string & path) { return inference.open(path); }

  void run() override
  {
    if (const auto * image = this->Port::template get<modules::CamToDet>()) {
      this->Port::template send<Submitted>(inference.apply(*image));
    }
  }
};

/// 运行时资源在启动阶段创建，导出结构时无需连接外设。
template <typename Parent>
struct TrackingProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  using typename tact::Process<Parent>::GlobalAccess;
  SerialSamples samples;
  tact::GlobalBus<TargetParams, TargetParamsTopic>::ReadOnly selection;
  void init() override
  {
    CREATE_GLOBAL_BUS(samples.gimbal);
    CREATE_GLOBAL_BUS(selection);
  }

  struct State
  {
    TrackingProcess & owner;
    Detector & detector;
    auto_aim::Solver solver;
    auto_aim::Tracker tracker;
    auto_aim::Aimer aimer;
    auto_aim::Shooter shooter;
    auto_aim::multithread::CommandGener commandgener;
    io::GimbalMode last_mode = io::GimbalMode::IDLE;

    State(const std::string & path, TrackingProcess & process, Detector & inference)
    : owner(process),
      detector(inference),
      solver(path),
      tracker(path, solver),
      aimer(path),
      shooter(path),
      commandgener(
        shooter, aimer, [this](const io::Command & cmd) { owner.parent().send_command(cmd); }, true)
    {
    }

    void apply(const Detector::Slot & frame)
    {
      auto t0 = std::chrono::steady_clock::now();
      auto [img, armors, t] = detector.resolve(frame);
      const auto gs = owner.samples.at(t - 1ms);
      if (!gs) return;
      const auto q = gs->q;
      const auto mode = gs->mode;

      if (last_mode != mode) {
        omniscope::log("INFO", "Switch to {}", static_cast<int>(mode));
        last_mode = mode;
      }

      solver.set_R_gimbal2world(q);

      Eigen::Vector3d ypr = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

      auto_aim::Target::rank(armors, owner.selection.value().enemy);
      auto targets = tracker.track(armors, t);

      commandgener.push(targets, t, gs->bullet_speed, ypr);  // 发送给决策线程

      /// debug
      tools::draw_text(img, fmt::format("[{}]", tracker.state()), {10, 30}, {255, 255, 255});

      nlohmann::json data;
      data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

      // 装甲板原始观测数据
      data["armor_num"] = armors.size();
      if (!armors.empty()) {
        auto min_x = 1e10;
        auto & armor = armors.front();
        for (auto & a : armors) {
          if (a.center.x < min_x) {
            min_x = a.center.x;
            armor = a;
          }
        }  //always left
        solver.solve(armor);
        data["armor_x"] = armor.xyz_in_world[0];
        data["armor_y"] = armor.xyz_in_world[1];
        data["armor_yaw"] = armor.ypr_in_world[0] * 57.3;
        data["armor_yaw_raw"] = armor.yaw_raw * 57.3;
      }

      if (!targets.empty()) {
        auto target = targets.front();

        // 当前帧target更新后
        std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
        for (const Eigen::Vector4d & xyza : armor_xyza_list) {
          auto image_points =
            solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
          tools::draw_points(img, image_points, {0, 255, 0});
        }

        // aimer瞄准位置
        auto aim_point = commandgener.aim_point();
        Eigen::Vector4d aim_xyza = aim_point.xyza;
        auto image_points =
          solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
        if (aim_point.valid)
          tools::draw_points(img, image_points, {0, 0, 255});
        else
          tools::draw_points(img, image_points, {255, 0, 0});

        // 观测器内部数据
        Eigen::VectorXd x = target.ekf_x();
        data["x"] = x[0];
        data["vx"] = x[1];
        data["y"] = x[2];
        data["vy"] = x[3];
        data["z"] = x[4];
        data["vz"] = x[5];
        data["a"] = x[6] * 57.3;
        data["w"] = x[7];
        data["r"] = x[8];
        data["l"] = x[9];
        data["h"] = x[10];
        data["last_id"] = target.last_id;

        // 卡方检验数据
        data["residual_yaw"] = target.ekf().data.at("residual_yaw");
        data["residual_pitch"] = target.ekf().data.at("residual_pitch");
        data["residual_distance"] = target.ekf().data.at("residual_distance");
        data["residual_angle"] = target.ekf().data.at("residual_angle");
        data["nis"] = target.ekf().data.at("nis");
        data["nees"] = target.ekf().data.at("nees");
        data["nis_fail"] = target.ekf().data.at("nis_fail");
        data["nees_fail"] = target.ekf().data.at("nees_fail");
        data["recent_nis_failures"] = target.ekf().data.at("recent_nis_failures");

        omniscope::plot_markers(tools::viz::kalman_markers(target));
      }

      // 云台响应情况
      data["gimbal_yaw"] = ypr[0] * 57.3;
      data["gimbal_pitch"] = ypr[1] * 57.3;
      data["bullet_speed"] = gs->bullet_speed;

      omniscope::plot(data);
      omniscope::plot_image(img, {{"name", "reprojection"}});
    }
  };

  std::unique_ptr<State> state;

  void apply(const Detector::Slot & frame) { state->apply(frame); }

  void start(const std::string & path, Detector & inference)
  {
    state = std::make_unique<State>(path, *this, inference);
  }
};

template <typename App>
using TrackingModule =
  modules::InputStage<App, Detector::Slot, Submitted, TrackingProcess, CommandOutput>;

}  // namespace modules::async_aim

#endif  // MODULES_AUTO_AIM_MULTITHREAD_ASYNC_MODULES_HPP
