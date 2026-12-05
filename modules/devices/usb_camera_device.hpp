#ifndef MODULES_DEVICES_USB_CAMERA_DEVICE_HPP
#define MODULES_DEVICES_USB_CAMERA_DEVICE_HPP

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "io/usbcamera/usbcamera.hpp"
#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/image_frame.hpp"

namespace modules
{
namespace devices
{

template <typename App, typename OutTopic, int Id>
struct UsbCameraDevice : tact::Device<App, tact::OutPort<types::ImageFrame, OutTopic>>
{
  using Base = tact::Device<App, tact::OutPort<types::ImageFrame, OutTopic>>;
  using typename Base::Port;

  static constexpr int kId = Id;

  std::atomic<int> next_id{0};
  std::atomic<bool> armor_visible{true};
  std::atomic<bool> pump{false};
  std::atomic<bool> enabled{true};

  explicit UsbCameraDevice(App & parent, std::string config_path = {}, std::string open_name = {})
  : Base(parent), config_path_(std::move(config_path)), open_name_(std::move(open_name))
  {}

  UsbCameraDevice(const UsbCameraDevice &) = delete;
  UsbCameraDevice & operator=(const UsbCameraDevice &) = delete;

  ~UsbCameraDevice() { request_stop(); }

  void spin_once() override
  {
    if (pump.load()) {
      capture_once();
    }
  }

  void start()
  {
    std::lock_guard<std::mutex> lock(join_mu_);
    if (impl_ == nullptr && !config_path_.empty() && !open_name_.empty()) {
      impl_ = std::make_unique<io::USBCamera>(open_name_, config_path_);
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
  std::string open_name_;
  std::unique_ptr<io::USBCamera> impl_;
  std::mutex join_mu_;
  std::thread worker_;
};

}  // namespace devices
}  // namespace modules

#endif  // MODULES_DEVICES_USB_CAMERA_DEVICE_HPP
