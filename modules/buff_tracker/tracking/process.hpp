#pragma once

#include <cstdint>
#include <memory>
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>
#endif
#include <optional>
#include <string>

#include "Driver/serial_bus/protocol.hpp"
#include "methods/detector/buff/buff_type.hpp"
#ifdef AUTO_AIM_WITH_BUFF_RUNTIME
#include "methods/planner/buff/buff_aimer.hpp"
#include "methods/planner/trajectory.hpp"
#include "methods/tracker/buff/buff_solver.hpp"
#include "methods/tracker/buff/buff_target.hpp"
#endif
#include "modules/detector/buff_frame.hpp"
#include "modules/tact.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/params/assemble.hpp"
#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace modules
{

/// 解算、跟踪并瞄准。命令交给父模块的 OutPort，不在本过程写串口。
template <typename Parent>
struct BuffTrackingProcess : tact::Process<Parent>
{
  using Base = tact::Process<Parent>;

  SerialSamples samples;
  tact::ParamReader params;
  auto_aim::Calibration calibration;
  BuffParams aim;
  std::uint64_t generation = ~std::uint64_t{0};

#ifdef AUTO_AIM_WITH_BUFF_RUNTIME
  struct State
  {
    BuffTrackingProcess & owner;
    auto_buff::Solver solver;
    auto_buff::SmallTarget target;
    auto_buff::Aimer aimer;

    explicit State(BuffTrackingProcess & process)
    : owner(process), solver(process.calibration), aimer(process.aim)
    {
    }

    /// 有云台姿态才规划；没有姿态这一拍不下发。
    ///
    /// @param frame 检测输出的能量机关观测
    /// @return 有姿态时带控制量的云台命令
    std::optional<io::GimbalCommand> apply(const BuffFrame & frame)
    {
      if (owner.params.value().advanced(owner.generation)) {
        owner.calibration = assemble_calibration(owner.params.value());
        owner.aim = assemble_buff(owner.params.value());
        solver.apply_params(owner.calibration);
        aimer.apply_params(owner.aim);
      }
      auto img = frame.image.img;
      auto t = frame.image.timestamp;
      const auto pose = owner.samples.at(t);
      if (!pose) {
        return std::nullopt;
      }
      const auto q = pose->q;
      const auto gs = *owner.samples.gimbal.latest();

      // -------------- 打符核心逻辑 --------------

      solver.set_R_gimbal2world(q);

      auto power_runes = frame.rune;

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
      // -------------- 调试输出 --------------

#ifdef AUTO_AIM_WITH_OMNISCOPE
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
#endif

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

#ifdef AUTO_AIM_WITH_OMNISCOPE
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
#endif
      }

#ifdef AUTO_AIM_WITH_OMNISCOPE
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
#endif
      return command;
    }
  };

  std::unique_ptr<State> state;
#endif

  /// @param parent 父跟踪 Module
  explicit BuffTrackingProcess(Parent & parent) : Base(parent) {}

  void init() override
  {
    this->InitBus(samples.gimbal);
    this->initParam(params);
    calibration = assemble_calibration(params.value());
    aim = assemble_buff(params.value());
    generation = params.value().generation();
#ifdef AUTO_AIM_WITH_BUFF_RUNTIME
    state = std::make_unique<State>(*this);
#endif
  }

  /// @param frame 检测输出的能量机关观测
  /// @return 有云台姿态时带控制量；没有姿态则为空
  std::optional<io::GimbalCommand> apply(const BuffFrame & frame)
  {
#ifdef AUTO_AIM_WITH_BUFF_RUNTIME
    return state->apply(frame);
#else
    (void)frame;
    return std::nullopt;
#endif
  }
};

}  // namespace modules
