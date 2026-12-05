#ifndef MODULES_DEVICES_CAMERA_DEVICE_HPP
#define MODULES_DEVICES_CAMERA_DEVICE_HPP

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "io/camera.hpp"
#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/image_frame.hpp"

namespace modules
{
namespace devices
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

  explicit CameraDevice(App & parent, std::string config_path = {})
  : Base(parent), config_path_(std::move(config_path))
  {}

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
    if (impl_ == nullptr && !config_path_.empty()) {
      impl_ = std::make_unique<io::Camera>(config_path_);
    }
    if (worker_.joinable()) {
      return;
    }
    worker_ = std::thread([this] {
      while (!this->stopping()) {
        capture_once();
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
    if (impl_ != nullptr) {
      impl_->read(frame.img, frame.timestamp);
    } else {
      frame.timestamp = std::chrono::steady_clock::now();
      frame.img = cv::Mat::zeros(64, 64, CV_8UC3);
    }
    frame.armor_visible = armor_visible.load();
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
  std::string config_path_;
  std::unique_ptr<io::Camera> impl_;
  std::mutex join_mu_;
  std::thread worker_;
};

}  // namespace devices
}  // namespace modules

#endif  // MODULES_DEVICES_CAMERA_DEVICE_HPP
