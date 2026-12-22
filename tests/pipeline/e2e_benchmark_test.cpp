#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <utility>

#include "devices/fake/fake_camera_device.hpp"
#include "devices/fake/fake_uart_rx_device.hpp"
#include "devices/fake/fake_uart_tx_module.hpp"
#include "modules/armor_detector/armor_detector.h"
#include "modules/armor_tracker/armor_tracker.h"
#include "modules/params/parameters.hpp"
#include "modules/planner/planner.h"
#include "modules/tact.hpp"
#include "tact/component/application.hpp"

namespace
{

using FakeAppBase = tact::Application<
  modules::Parameters, modules::FakeCameraDevice, modules::FakeUartRxDevice,
  modules::FakeUartTxModule, modules::ArmorDetector, modules::ArmorTracker, modules::PlannerModule>;

struct FakeApplication : FakeAppBase
{
  explicit FakeApplication(std::string cfg)
  : FakeAppBase(tact::componentArgs<modules::Parameters>(std::move(cfg)))
  {
  }
};

}  // namespace

int main()
{
  const std::string cfg = std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml";
  FakeApplication app(cfg);
  app.init();

  auto & params = app.getComponent<modules::Parameters>();
  auto & cam = app.getComponent<modules::FakeCameraDevice>();
  auto & rx = app.getComponent<modules::FakeUartRxDevice>();
  auto & tracker = app.getComponent<modules::ArmorTracker>();

  std::thread stopper([&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    params.set("fire_thresh", 0.05);
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    cam.stop();
    rx.stop();
    app.request_stop();
  });

  const auto t_start = std::chrono::steady_clock::now();
  app.spin();
  const auto t_end = std::chrono::steady_clock::now();
  stopper.join();

  const double elapsed_ms =
    std::chrono::duration<double, std::milli>(t_end - t_start).count();
  const int frames = cam.produced_count();
  const double fps = frames > 0 ? (frames * 1000.0 / elapsed_ms) : 0.0;

  std::printf(
    "e2e_benchmark_test (FakeCamera + FakeRxUART + FakeTxUART + spin): "
    "%d frames in %.2f ms (%.1f FPS), param_gen=%llu\n",
    frames, elapsed_ms, fps,
    static_cast<unsigned long long>(tracker.select.params.value().generation()));
  return frames > 0 ? 0 : 1;
}
