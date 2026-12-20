#include <chrono>
#include <iostream>

#include "apps/auto_aim_debug_mpc/application.hpp"
#include "devices/camera/camera_device.hpp"
#include "modules/params/parameters.hpp"

namespace
{

/// 不启动相机，记录通过真实端口传递的帧。
template <typename Parent>
struct Probe : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  int calls = 0;
  modules::ImageFrame received;

  void apply(const modules::ImageFrame & frame)
  {
    ++calls;
    received = frame;
  }
};

template <typename App>
struct Consumer : tact::Module<
                    App, tact::InputTrigger<modules::RawImage>,
                    tact::InPort<modules::ImageFrame, modules::RawImage>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<modules::RawImage>,
    tact::InPort<modules::ImageFrame, modules::RawImage>>;
  using typename Base::Port;
  explicit Consumer(App & app) : Base(app), process(*this) {}
  Probe<Consumer> process;
  void run() override
  {
    if (const auto * frame = this->Port::template get<modules::RawImage>()) process.apply(*frame);
  }
};

struct Application : tact::Application<>
{
  const std::string source = tools::project_path("configs/sentry_src.yaml");
  modules::Parameters<Application> params{*this, source};
  modules::CameraDevice<Application> camera{*this};
  Consumer<Application> consumer{*this};
};

}  // namespace

int main()
{
  // 只有参数服务器能接触原始 YAML，算法构造时没有可供二次读取的文件路径。
  auto yaml = tools::load("configs/sentry_src.yaml");
  yaml["fire_thresh"] = 0.03125;
  yaml["ekf"]["enable_ego_acc"] = true;
  yaml["ekf"]["m_ax"] = 12.5;
  auto_aim_debug_mpc::Application pipeline(YAML::Dump(yaml));
  pipeline.init();
  const auto & tracking = pipeline.tracker.process;
  const auto & planning = pipeline.planner.plan;
  if (
    !tracking.solver || !tracking.tracker || !planning.planner ||
    planning.planner->fire_thresh() != 0.03125 || !tracking.track_params.ekf.enable_ego_acc ||
    tracking.track_params.ekf.m_ax != 12.5) {
    std::cerr << "参数服务器未在 init 阶段完成跟踪和规划初始化\n";
    return 1;
  }

  Application app;
  app.init();
  const auto timestamp = std::chrono::steady_clock::now();
  cv::Mat image(2, 2, CV_8UC1, cv::Scalar(42));
  app.spin_once();
  app.camera.inject({image, timestamp, 7});
  app.spin_once();
  const auto & probe = app.consumer.process;
  if (
    probe.calls != 1 || probe.received.img.data != image.data ||
    probe.received.timestamp != timestamp || probe.received.id != 7) {
    std::cerr << "相机帧的内容、时间戳或消费次数异常\n";
    return 1;
  }
  return 0;
}
