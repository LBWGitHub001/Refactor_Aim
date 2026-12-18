#ifndef MODULES_FRAME_PIPELINE_HPP
#define MODULES_FRAME_PIPELINE_HPP

#include <memory>
#include <string>
#include <utility>

#include "modules/camera/camera_module.hpp"
#include "modules/detector/detector_module.hpp"
#include "tools/yaml.hpp"

namespace modules
{

/// 按应用装配选择参数集合，能量机关和异步检测自行管理算法参数。
template <typename App, bool WithDetector>
struct FrameInitial : tact::ParaServer<App>
{
  FrameInitial(App & app, std::string path) : tact::ParaServer<App>(app), path_(std::move(path)) {}

  void init() override
  {
    this->load_file(path_);
    this->template publish<io::CameraParams, CameraParamsTopic>("");
    if constexpr (WithDetector) {
      this->template publish<auto_aim::DetectParams, DetectParamsTopic>("");
    }
  }

private:
  const std::string path_;
};

/// 驱动由应用显式打开，先于使用它的过程构造，后于过程释放。
template <typename App, typename Driver>
struct DriverDevice : tact::Device<App>
{
  using tact::Device<App>::Device;
  std::unique_ptr<Driver> driver;

  template <typename... Args>
  Driver & open(Args &&... args)
  {
    driver = std::make_unique<Driver>(std::forward<Args>(args)...);
    return *driver;
  }
};

/// 消费一条输入线，在当前模块线程调用具体应用的处理步骤。
template <typename App, typename Frame, typename Topic, template <typename> class Process>
struct InputStage : tact::Module<App, tact::InputTrigger<Topic>, tact::InPort<Frame, Topic>>
{
  using Base = tact::Module<App, tact::InputTrigger<Topic>, tact::InPort<Frame, Topic>>;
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

  Process<InputStage> process;
};

}  // namespace modules

#endif  // MODULES_FRAME_PIPELINE_HPP
