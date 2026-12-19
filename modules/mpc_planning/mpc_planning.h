#pragma once

#include "modules/mpc_planning/plan/process.hpp"

namespace modules
{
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

  void send_command(io::GimbalCommand command)
  {
    this->Port::template send<PlanToUart>(std::move(command));
  }

  void run() override;
};
}  // namespace modules

#include "mpc_planning.cpp"
