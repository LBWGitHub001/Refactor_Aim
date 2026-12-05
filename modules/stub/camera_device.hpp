#ifndef MODULES_STUB_CAMERA_DEVICE_HPP
#define MODULES_STUB_CAMERA_DEVICE_HPP

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/image_frame.hpp"

namespace modules
{
namespace stub
{

template <typename App, typename OutTopic = CamToDet>
struct CameraDevice : tact::Device<App, tact::OutPort<types::ImageFrame, OutTopic>>
{
  using Base = tact::Device<App, tact::OutPort<types::ImageFrame, OutTopic>>;
  using typename Base::Port;

  std::atomic<int> next_id{0};
  std::atomic<bool> armor_visible{true};
  std::atomic<bool> scene_rune{false};
  std::atomic<bool> pump{false};
  std::atomic<bool> enabled{true};

  explicit CameraDevice(App & parent, std::string = {}) : Base(parent) {}

  CameraDevice(const CameraDevice &) = delete;
  CameraDevice & operator=(const CameraDevice &) = delete;

  ~CameraDevice() { request_stop(); }

  void spin_once() override
  {
    if (pump.load()) {
      capture_once();
    }
  }

  void start()
  {
    std::lock_guard<std::mutex> lock(join_mu_);
    if (worker_.joinable()) {
      return;
    }
    worker_ = std::thread([this] {
      while (!this->stopping()) {
        capture_once();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    });
  }

  void capture_once()
  {
    if (!enabled.load()) {
      return;
    }
    types::ImageFrame frame;
    frame.id = next_id.fetch_add(1);
    frame.timestamp = std::chrono::steady_clock::now();
    frame.armor_visible = armor_visible.load();
    frame.img = cv::Mat::zeros(64, 64, CV_8UC3);
    this->parent().cboard.publish_pose(frame.timestamp);
    this->Port::template send<OutTopic>(std::move(frame));
  }

  void request_stop() override
  {
    tact::IPlugin::request_stop();
    std::lock_guard<std::mutex> lock(join_mu_);
    if (worker_.joinable()) {
      worker_.join();
    }
  }

 private:
  std::mutex join_mu_;
  std::thread worker_;
};

}  // namespace stub
}  // namespace modules

#endif  // MODULES_STUB_CAMERA_DEVICE_HPP
