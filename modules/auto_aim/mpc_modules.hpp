#ifndef MODULES_AUTO_AIM_MPC_MODULES_HPP
#define MODULES_AUTO_AIM_MPC_MODULES_HPP

#include <optional>
#include <omniscope/omniscope.hpp>
#include "modules/tracker/kalman_markers.hpp"
#include "tools/math_tools.hpp"

#include "modules/auto_aim/planner/planner.hpp"
#include "modules/auto_aim/tracker.hpp"
#include "modules/frame_pipeline.hpp"
#include "modules/detector/frame.hpp"
#include "tools/img_tools.hpp"

namespace modules
{

/// 目标与观测一起跨线程发布，规划线程始终持有同一帧的快照。
struct TrackingSample
{
  std::optional<auto_aim::TrackState> target;
  std::list<auto_aim::Armor> armors;
};
struct TrackingOutput
{
};
struct ProjectionOutput
{
};

/// 跟踪器引用求解器，两者由同一过程持有并按相反顺序释放。
template <typename Parent, typename Policy>
struct TrackingProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  std::unique_ptr<auto_aim::Solver> solver;
  std::unique_ptr<auto_aim::Tracker> tracker;

  using typename tact::Process<Parent>::GlobalAccess;
  SerialSamples samples;

  void init() override
  {
    CREATE_GLOBAL_BUS(samples.gimbal);
    if constexpr (Policy::kChassis) {
      CREATE_GLOBAL_BUS(samples.chassis);
      CREATE_GLOBAL_BUS(samples.reference);
    }
  }

  void start(const std::string & path)
  {
    solver = std::make_unique<auto_aim::Solver>(path);
    tracker = std::make_unique<auto_aim::Tracker>(path, *solver);
  }

  TrackingSample apply(const ArmorFrame & frame)
  {
    TrackingSample sample;
    sample.armors = frame.armors;
    const auto pose = samples.at(frame.image.timestamp);
    if (!pose) return sample;
    solver->set_R_gimbal2world(pose->q);
    auto targets = Policy::track(samples, *tracker, sample.armors, frame.image.timestamp);
    if (!targets.empty()) {
      sample.target = targets.front();
    }
    return sample;
  }

  void draw(cv::Mat img, const auto_aim::TrackState & target, const Eigen::Vector4d * projection)
  {
    for (const auto & xyza : target.armor_xyza_list()) {
      auto points =
        solver->reproject_armor(xyza.head<3>(), xyza[3], target.armor_type, target.name);
      tools::draw_points(img, points, {0, 255, 0});
    }
    if (projection) {
      auto points = solver->reproject_armor(
        projection->head<3>(), (*projection)[3], target.armor_type, target.name);
      tools::draw_points(img, points, {0, 0, 255});
    }
  }
};

/// 仅检测结果触发跟踪，投影反馈按需读取。
template <typename App, typename Policy>
struct MpcTracking
: tact::Module<
    App, tact::InputTrigger<TargetToTrack>, tact::InPort<ArmorFrame, TargetToTrack>,
    tact::OutPort<TrackingSample, TrackingOutput>, tact::InPort<Eigen::Vector4d, ProjectionOutput>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<TargetToTrack>, tact::InPort<ArmorFrame, TargetToTrack>,
    tact::OutPort<TrackingSample, TrackingOutput>, tact::InPort<Eigen::Vector4d, ProjectionOutput>>;
  using typename Base::Port;
  explicit MpcTracking(App & app) : Base(app), process(*this) {}

  TrackingProcess<MpcTracking, Policy> process;

  void start(const std::string & path) { process.start(path); }

  void run() override
  {
    const auto * frame = this->Port::template get<TargetToTrack>();
    if (!frame) {
      return;
    }
    auto sample = process.apply(*frame);
    if (sample.target) {
      process.draw(frame->image.img, *sample.target, this->Port::template get<ProjectionOutput>());
    }
    this->Port::template send<TrackingOutput>(std::move(sample));
    omniscope::plot_image(frame->image.img, {{"name", "reprojection"}});
  }
};

/// 共享规划、命令发送与诊断。策略只负责设备特有的状态和观测。
template <typename Parent, typename Policy>
struct MpcPlanProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  using typename tact::Process<Parent>::GlobalAccess;
  SerialSamples samples;
  void init() override
  {
    CREATE_GLOBAL_BUS(samples.gimbal);
    if constexpr (Policy::kChassis) {
      CREATE_GLOBAL_BUS(samples.chassis);
    }
  }
  std::unique_ptr<auto_aim::Planner> planner;
  std::chrono::steady_clock::time_point t0{};
  uint16_t last_bullet_count = 0;

  void start(const std::string & path)
  {
    planner = std::make_unique<auto_aim::Planner>(path);
    t0 = std::chrono::steady_clock::now();
  }

  void apply(const modules::TrackingSample & sample)
  {
    const auto * current = samples.gimbal.latest();
    if (!current) return;
    const auto & target = sample.target;
    const auto gs = *current;
    auto plan = planner->plan(target, gs.bullet_speed);
    const auto yaw_err = tools::limit_rad(plan.yaw0 - gs.yaw);
    const auto pitch_err = plan.pitch0 + gs.pitch;
    const auto yp_error = std::hypot(yaw_err, pitch_err);
    const bool fire = yp_error < planner->fire_thresh();
    if (plan.control) {
      this->parent().send_command(io::GimbalCommand{
        plan.control, fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
        plan.pitch_acc});
    }
    auto fired = gs.bullet_count > last_bullet_count;
    last_bullet_count = gs.bullet_count;

    nlohmann::json data;
    data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

    data["gimbal_yaw"] = gs.yaw;
    data["gimbal_yaw_vel"] = gs.yaw_vel;
    data["gimbal_pitch"] = gs.pitch;
    data["gimbal_pitch_vel"] = gs.pitch_vel;

    data["plan_yaw"] = plan.yaw;
    data["plan_yaw_vel"] = plan.yaw_vel;
    data["plan_yaw_acc"] = plan.yaw_acc;

    data["plan_pitch"] = plan.pitch;
    data["plan_pitch_vel"] = plan.pitch_vel;
    data["plan_pitch_acc"] = plan.pitch_acc;

    data["plan_pitch0"] = plan.pitch0;
    data["plan_yaw0"] = plan.yaw0;
    data["111111111111111"] = yp_error;

    data["fire"] = fire ? 1 : 0;
    data["fired"] = fired ? 1 : 0;

    if (target.has_value()) {
      data["target_x"] = target->ekf_x()[0];  //z
      data["target_vx"] = target->ekf_x()[1];
      data["target_y"] = target->ekf_x()[2];  //z
      data["target_vy"] = target->ekf_x()[3];
      data["target_z"] = target->ekf_x()[4];   //z
      data["target_vz"] = target->ekf_x()[5];  //vz
      data["target_yaw"] = target->ekf_x()[6];
      data["target_yaw_vel"] = target->ekf_x()[7];
    }
    Policy::append_debug(samples, sample, data);
    if (target.has_value()) {
      data["w"] = target->ekf_x()[7];
      omniscope::plot_markers(tools::viz::kalman_markers(*target));
    } else {
      data["w"] = 0.0;
    }
    omniscope::plot(data);
  }
};

/// 规划与跟踪独立运行，周期由 TacT 负责。
template <typename App, typename Policy>
struct MpcPlanning : tact::Module<
                       App, tact::Timer<10>, tact::InPort<TrackingSample, TrackingOutput>,
                       tact::OutPort<Eigen::Vector4d, ProjectionOutput>, CommandOutput>
{
  using Base = tact::Module<
    App, tact::Timer<10>, tact::InPort<TrackingSample, TrackingOutput>,
    tact::OutPort<Eigen::Vector4d, ProjectionOutput>, CommandOutput>;
  using typename Base::Port;
  explicit MpcPlanning(App & app) : Base(app), process(*this) {}

  MpcPlanProcess<MpcPlanning, Policy> process;

  void start(const std::string & path) { process.start(path); }

  void send_command(io::GimbalCommand command)
  {
    this->Port::template send<PlanToUart>(std::move(command));
  }

  void run() override
  {
    const auto * sample = this->Port::template get<TrackingOutput>();
    static const TrackingSample empty;
    process.apply(sample ? *sample : empty);
    if (sample && sample->target) {
      this->Port::template send<ProjectionOutput>(Eigen::Vector4d(process.planner->debug_xyza));
    }
  }
};

}  // namespace modules

#endif  // MODULES_AUTO_AIM_MPC_MODULES_HPP
