#include <chrono>
#include <iostream>

#include "modules/frame_pipeline.hpp"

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

struct Application : tact::Application<>
{
  const std::string source = tools::project_path("configs/sentry_src.yaml");
  modules::FrameInitial<Application, false> params{*this, source};
  modules::CameraDevice<Application> camera{*this};
  modules::InputStage<Application, modules::ImageFrame, modules::CamToDet, Probe> consumer{*this};
};

}  // namespace

int main()
{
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
