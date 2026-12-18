#ifndef MODULES_FRAME_PIPELINE_HPP
#define MODULES_FRAME_PIPELINE_HPP

#include <optional>
#include <memory>
#include <string>
#include <utility>

#include "modules/camera/camera_module.hpp"
#include "modules/detector/detector_module.hpp"
#include "tools/yaml.hpp"
#include "modules/uart/uart_module.hpp"
#include "Driver/command.hpp"

#include "modules/target/target_params.hpp"

namespace modules
{

/// 按应用装配选择参数集合，能量机关和异步检测自行管理算法参数。
template <typename App, bool WithDetector, bool WithTarget = false>
struct FrameInitial : tact::ParaServer<App>
{
  FrameInitial(App & app, std::string path) : tact::ParaServer<App>(app), path_(std::move(path)) {}

  void init() override
  {
    this->load_file(path_);
    this->template publish<io::CameraParams, CameraParamsTopic>("");
    this->template publish<io::UartParams, UartParamsTopic>("");
    if constexpr (WithTarget) {
      this->template publish<TargetParams, TargetParamsTopic>("");
    }
    if constexpr (WithDetector) {
      this->template publish<auto_aim::DetectParams, DetectParamsTopic>("");
    }
  }

private:
  const std::string path_;
};

/// 只读串口采样。每个使用者在 init 中绑定自己的句柄，读取不依赖硬件对象。
struct SerialSamples
{
  tact::GlobalBus<io::GimbalState, GimbalStateTopic>::ReadOnly gimbal;
  tact::GlobalBus<io::ChassisState, ChassisStateTopic>::ReadOnly chassis;
  tact::GlobalBus<io::ReferenceState, ReferenceStateTopic>::ReadOnly reference;

  std::optional<io::GimbalState> at(std::chrono::steady_clock::time_point t) const
  {
    auto sample = gimbal.at(to_ts(t));
    if (!sample) return std::nullopt;
    return *sample->get();
  }
};

/// 输出命令走单独的 Port，接收状态走 GSM。
using CommandOutput = tact::OutPort<io::GimbalCommand, PlanToUart>;

/// 消费一条输入线，在当前模块线程调用具体应用的处理步骤。
template <
  typename App, typename Frame, typename Topic, template <typename> class Process,
  typename... Outputs>
struct InputStage
: tact::Module<App, tact::InputTrigger<Topic>, tact::InPort<Frame, Topic>, Outputs...>
{
  using Base = tact::Module<App, tact::InputTrigger<Topic>, tact::InPort<Frame, Topic>, Outputs...>;
  using typename Base::Port;

  explicit InputStage(App & app) : Base(app), process(*this) {}

  template <typename... Args>
  void start(Args &&... args)
  {
    process.start(std::forward<Args>(args)...);
  }

  void run() override
  {
    if (const auto * frame = this->Port::template get<Topic>()) {
      process.apply(*frame);
    }
  }

  void send_command(const io::Command & command)
  {
    io::GimbalCommand output{};
    output.control = command.control;
    output.fire = command.shoot;
    output.yaw = static_cast<float>(command.yaw);
    output.pitch = static_cast<float>(command.pitch);
    send_command(output);
  }

  void send_command(io::GimbalCommand command)
  {
    this->Port::template send<PlanToUart>(std::move(command));
  }

  Process<InputStage> process;
};

}  // namespace modules

#endif  // MODULES_FRAME_PIPELINE_HPP
