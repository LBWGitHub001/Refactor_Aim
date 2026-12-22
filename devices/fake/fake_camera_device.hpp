#ifndef DEVICES_FAKE_FAKE_CAMERA_DEVICE_HPP
#define DEVICES_FAKE_FAKE_CAMERA_DEVICE_HPP

#include <atomic>
#include <chrono>
#include <thread>

#include <opencv2/core.hpp>

#include "modules/camera/frame.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 假相机 Device：自有采集线程按固定间隔向 `RawImage` 推送图像帧。
struct FakeCameraDevice : tact::Device<Host, tact::OutPort<ImageFrame, "RawImage">>
{
  using Base = tact::Device<Host, tact::OutPort<ImageFrame, "RawImage">>;

  explicit FakeCameraDevice(Host & parent) : Base(parent) {}
  FakeCameraDevice(const FakeCameraDevice &) = delete;
  FakeCameraDevice & operator=(const FakeCameraDevice &) = delete;
  ~FakeCameraDevice() override { stop(); }

  void init() override
  {
    running_.store(true);
    thread_ = std::thread([this] {
      cv::Mat img(720, 1280, CV_8UC3, cv::Scalar(12, 12, 12));
      int id = 0;
      while (running_.load()) {
        ImageFrame frame;
        frame.img = img;
        frame.timestamp = std::chrono::steady_clock::now();
        frame.id = ++id;
        this->template send<"RawImage">(std::move(frame));
        produced_.fetch_add(1);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    });
  }

  void stop()
  {
    running_.store(false);
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  int produced_count() const { return produced_.load(); }

private:
  std::atomic<bool> running_{false};
  std::atomic<int> produced_{0};
  std::thread thread_;
};

}  // namespace modules

#endif  // DEVICES_FAKE_FAKE_CAMERA_DEVICE_HPP
