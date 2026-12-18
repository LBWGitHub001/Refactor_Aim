#ifndef MODULES_AUTO_BUFF_BUFF_MODULE_HPP
#define MODULES_AUTO_BUFF_BUFF_MODULE_HPP

#include <fmt/format.h>

#include <string>

#include "modules/frame_pipeline.hpp"
#include "Driver/serial_bus/protocol.hpp"
#include "modules/auto_buff/buff_aimer.hpp"
#include "modules/auto_buff/buff_detector.hpp"
#include "modules/auto_buff/buff_solver.hpp"
#include "modules/auto_buff/buff_target.hpp"
#include "modules/auto_buff/buff_type.hpp"
#include "tools/img_tools.hpp"
#include <omniscope/omniscope.hpp>
#include "tools/yaml.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace modules::buff
{
using namespace std::chrono_literals;

/// 运行时资源在启动阶段创建，导出结构时无需连接外设。
template <typename Parent>
struct BuffProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  using typename tact::Process<Parent>::GlobalAccess;
  SerialSamples samples;
  void init() override { CREATE_GLOBAL_BUS(samples.gimbal); }

  struct State
  {
    BuffProcess & owner;
    auto_buff::Buff_Detector detector;
    auto_buff::Solver solver;
    auto_buff::SmallTarget target;
    auto_buff::Aimer aimer;

    State(const std::string & path, BuffProcess & process)
    : owner(process), detector(path), solver(path), aimer(path)
    {
    }

    void apply(const modules::ImageFrame & frame)
    {
      auto img = frame.img;
      auto t = frame.timestamp;
      const auto pose = owner.samples.at(t);
      if (!pose) return;
      const auto q = pose->q;
      const auto gs = *owner.samples.gimbal.latest();

      // -------------- 打符核心逻辑 --------------

      solver.set_R_gimbal2world(q);

      auto power_runes = detector.detect(img);

      solver.solve(power_runes);

      target.get_target(power_runes, t);

      auto target_copy = target;

      auto plan = aimer.mpc_aim(target_copy, t, gs, true);

      io::GimbalCommand command{};
      command.control = plan.control;
      command.fire = plan.fire;
      command.yaw = plan.yaw;
      command.yaw_vel = plan.yaw_vel;
      command.yaw_acc = plan.yaw_acc;
      command.pitch = plan.pitch;
      command.pitch_vel = plan.pitch_vel;
      command.pitch_acc = plan.pitch_acc;
      owner.parent().send_command(command);
      // -------------- 调试输出 --------------

      nlohmann::json data;

      // buff原始观测数据
      if (power_runes.has_value()) {
        const auto & p = power_runes.value();
        data["buff_R_yaw"] = p.ypd_in_world[0];
        data["buff_R_pitch"] = p.ypd_in_world[1];
        data["buff_R_dis"] = p.ypd_in_world[2];
        data["buff_yaw"] = p.ypr_in_world[0] * 57.3;
        data["buff_pitch"] = p.ypr_in_world[1] * 57.3;
        data["buff_roll"] = p.ypr_in_world[2] * 57.3;
      }

      if (power_runes && !target.is_unsolve()) {
        auto & p = power_runes.value();

        // 显示
        for (int i = 0; i < 4; i++) tools::draw_point(img, p.target().points[i]);
        tools::draw_point(img, p.target().center, {0, 0, 255}, 3);
        tools::draw_point(img, p.r_center, {0, 0, 255}, 3);

        // 当前帧target更新后buff
        auto Rxyz_in_world_now = target.point_buff2world(Eigen::Vector3d(0.0, 0.0, 0.0));
        auto image_points =
          solver.reproject_buff(Rxyz_in_world_now, target.ekf_x()[4], target.ekf_x()[5]);
        tools::draw_points(
          img, std::vector<cv::Point2f>(image_points.begin(), image_points.begin() + 4),
          {0, 255, 0});
        tools::draw_points(
          img, std::vector<cv::Point2f>(image_points.begin() + 4, image_points.end()), {0, 255, 0});

        // buff瞄准位置(预测)
        auto Rxyz_in_world_pre = target.point_buff2world(Eigen::Vector3d(0.0, 0.0, 0.0));
        image_points =
          solver.reproject_buff(Rxyz_in_world_pre, target_copy.ekf_x()[4], target_copy.ekf_x()[5]);
        tools::draw_points(
          img, std::vector<cv::Point2f>(image_points.begin(), image_points.begin() + 4),
          {255, 0, 0});
        tools::draw_points(
          img, std::vector<cv::Point2f>(image_points.begin() + 4, image_points.end()), {255, 0, 0});

        // 观测器内部数据
        Eigen::VectorXd x = target.ekf_x();
        data["R_yaw"] = x[0];
        data["R_V_yaw"] = x[1];
        data["R_pitch"] = x[2];
        data["R_dis"] = x[3];
        data["yaw"] = x[4] * 57.3;

        data["angle"] = x[5] * 57.3;
        data["spd"] = x[6] * 57.3;
        if (x.size() >= 10) {
          data["spd"] = x[6];
          data["a"] = x[7];
          data["w"] = x[8];
          data["fi"] = x[9];
          data["spd0"] = target.spd;
        }
      }

      // 云台响应情况
      data["gimbal_yaw"] = gs.yaw * 57.3;
      data["gimbal_pitch"] = gs.pitch * 57.3;
      data["gimbal_yaw_vel"] = gs.yaw_vel * 57.3;
      data["gimbal_pitch_vel"] = gs.pitch_vel * 57.3;

      if (plan.control) {
        data["plan_yaw"] = plan.yaw * 57.3;
        data["plan_pitch"] = plan.pitch * 57.3;
        data["plan_yaw_vel"] = plan.yaw_vel * 57.3;
        data["plan_pitch_vel"] = plan.pitch_vel * 57.3;
        data["plan_yaw_acc"] = plan.yaw_acc * 57.3;
        data["plan_pitch_acc"] = plan.pitch_acc * 57.3;
        data["shoot"] = plan.fire ? 1 : 0;
      }

      omniscope::plot(data);
      omniscope::plot_image(img, {{"name", "result"}});
    }
  };

  std::unique_ptr<State> state;

  void apply(const modules::ImageFrame & frame) { state->apply(frame); }

  void start(const std::string & path) { state = std::make_unique<State>(path, *this); }
};

template <typename App>
using BuffModule =
  modules::InputStage<App, modules::ImageFrame, modules::CamToDet, BuffProcess, CommandOutput>;

}  // namespace modules::buff

#endif  // MODULES_AUTO_BUFF_BUFF_MODULE_HPP
