#include <chrono>
#include <cstdio>
#include <string>

#include <opencv2/core.hpp>

#include "apps/mpc_debug/application.hpp"

int main()
{
  const std::string cfg = std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml";
  mpc_debug::Application app(cfg);
  app.init();

  auto & params = app.getComponent<modules::Parameters>();
  auto & uart_rx = app.getComponent<modules::UartRxDevice>();
  auto & tracker = app.getComponent<modules::ArmorTracker>();
  auto & planner = app.getComponent<modules::PlannerModule>();
  auto & uart_tx = app.getComponent<modules::UartTxModule>();

  constexpr int kFrames = 30;
  cv::Mat fake_img(720, 1280, CV_8UC3, cv::Scalar(10, 10, 10));

  const auto t_start = std::chrono::steady_clock::now();
  for (int i = 0; i < kFrames; ++i) {
    const auto stamp = std::chrono::steady_clock::now();

    // 1. 假串口数据源：写入云台姿态到 GSM
    io::GimbalState gs{};
    gs.yaw = 0.1f * static_cast<float>(i % 5);
    gs.pitch = 0.0f;
    uart_rx.gimbal_bus.put(modules::to_ts(stamp), gs);

    // 2. 假相机数据源：构造图像帧并驱动跟踪与规划
    modules::ArmorFrame obs;
    obs.image.img = fake_img;
    obs.image.timestamp = stamp;
    obs.image.id = i + 1;

    auto selected = tracker.select.apply(obs);
    auto tracked = tracker.process.apply(selected);
    auto tick = planner.plan.apply(tracked);
    if (tick.command.has_value()) {
      uart_tx.send.apply(*tick.command);
    }

    // 3. 第 15 帧时测试运行期调参
    if (i == 15) {
      const auto gen_before = tracker.select.params.value().generation();
      params.set("fire_thresh", 0.05);
      if (tracker.select.params.value().generation() <= gen_before) {
        std::fprintf(stderr, "runtime param update did not advance generation\n");
        return 1;
      }
    }
  }
  const auto t_end = std::chrono::steady_clock::now();
  const double total_ms =
    std::chrono::duration<double, std::milli>(t_end - t_start).count();
  const double avg_ms = total_ms / kFrames;
  const double fps = 1000.0 / avg_ms;

  std::printf(
    "e2e_benchmark_test: %d frames in %.2f ms (avg %.3f ms/frame, %.1f FPS), param_gen=%llu\n",
    kFrames, total_ms, avg_ms, fps,
    static_cast<unsigned long long>(tracker.select.params.value().generation()));
  return 0;
}
