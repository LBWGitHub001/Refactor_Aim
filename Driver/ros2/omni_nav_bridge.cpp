#include "Driver/ros2/omni_nav_bridge.hpp"

#include <algorithm>
#include <atomic>
#include <mutex>
#include <thread>

#include "Driver/usbcamera/usbcamera.hpp"

#ifdef AUTO_AIM_WITH_ROS2
#include <rclcpp/rclcpp.hpp>
#endif

namespace io
{
namespace
{

class OmniNavBridgeBase : public OmniNavBridge
{
public:
  explicit OmniNavBridgeBase(OmniNavConfig config) : config_(std::move(config)) {}

  bool is_running() const noexcept override { return running_.load(std::memory_order_acquire); }

  void attach_camera(USBCamera * camera) override
  {
    if (!camera) return;
    std::lock_guard<std::mutex> lock(cam_mutex_);
    if (std::find(cameras_.begin(), cameras_.end(), camera) == cameras_.end()) {
      cameras_.push_back(camera);
    }
  }

  void attach_cameras(const std::vector<USBCamera *> & cameras) override
  {
    std::lock_guard<std::mutex> lock(cam_mutex_);
    for (USBCamera * camera : cameras) {
      if (!camera) continue;
      if (std::find(cameras_.begin(), cameras_.end(), camera) == cameras_.end()) {
        cameras_.push_back(camera);
      }
    }
  }

  void detach_cameras() override
  {
    std::lock_guard<std::mutex> lock(cam_mutex_);
    cameras_.clear();
  }

  std::size_t camera_count() const noexcept override
  {
    std::lock_guard<std::mutex> lock(cam_mutex_);
    return cameras_.size();
  }

  std::size_t poll_and_publish_cameras() override
  {
    if (!is_running()) return 0;

    std::vector<USBCamera *> snapshot;
    {
      std::lock_guard<std::mutex> lock(cam_mutex_);
      snapshot = cameras_;
    }

    std::size_t published = 0;
    for (USBCamera * cam : snapshot) {
      if (!cam) continue;
      OmniCameraFrame frame;
      cam->read(frame.image, frame.timestamp);
      if (frame.image.empty()) continue;
      frame.camera_name = cam->device_name;
      if (publish_camera_frame(frame)) {
        ++published;
      }
    }
    return published;
  }

  std::optional<NavCommand> latest_nav_command() const override
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    return latest_cmd_;
  }

  void set_nav_command_callback(std::function<void(const NavCommand &)> cb) override
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    cmd_cb_ = std::move(cb);
  }

  const OmniNavConfig & config() const noexcept override { return config_; }

protected:
  [[maybe_unused]] void dispatch_nav_command(const NavCommand & cmd)
  {
    std::function<void(const NavCommand &)> cb;
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      latest_cmd_ = cmd;
      cb = cmd_cb_;
    }
    if (cb) {
      cb(cmd);
    }
  }

  OmniNavConfig config_;
  std::atomic<bool> running_{false};

private:
  mutable std::mutex cam_mutex_;
  std::vector<USBCamera *> cameras_;

  mutable std::mutex cmd_mutex_;
  std::optional<NavCommand> latest_cmd_;
  std::function<void(const NavCommand &)> cmd_cb_;
};

#ifdef AUTO_AIM_WITH_ROS2

class Ros2OmniNavBridge final : public OmniNavBridgeBase
{
public:
  explicit Ros2OmniNavBridge(OmniNavConfig config) : OmniNavBridgeBase(std::move(config)) {}

  ~Ros2OmniNavBridge() override { stop(); }

  bool start() override
  {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (is_running()) return true;

    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    }

    node_ = std::make_shared<rclcpp::Node>(config_.node_name);
    // TODO(nav-protocol): create ROS2 publishers/subscriptions & executor spin once nav protocol
    // is finalized.
    running_.store(true, std::memory_order_release);
    return true;
  }

  void stop() override
  {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    running_.store(false, std::memory_order_release);
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    node_.reset();
  }

  bool publish_camera_frame(const OmniCameraFrame & frame) override
  {
    (void)frame;
    if (!is_running()) return false;
    // TODO(nav-protocol): serialize OmniCameraFrame and publish to
    // config_.camera_topic_prefix + "/" + frame.camera_name once nav protocol is finalized.
    return false;
  }

  bool publish_omni_result(const OmniNavTelemetry & telemetry) override
  {
    (void)telemetry;
    if (!is_running()) return false;
    // TODO(nav-protocol): serialize OmniNavTelemetry and publish to config_.omni_result_topic
    // once nav protocol is finalized.
    return false;
  }

private:
  std::mutex lifecycle_mutex_;
  std::shared_ptr<rclcpp::Node> node_;
  std::thread spin_thread_;
};

#else

class StubOmniNavBridge final : public OmniNavBridgeBase
{
public:
  explicit StubOmniNavBridge(OmniNavConfig config) : OmniNavBridgeBase(std::move(config)) {}

  bool start() override
  {
    running_.store(false, std::memory_order_release);
    return false;
  }

  void stop() override { running_.store(false, std::memory_order_release); }

  bool publish_camera_frame(const OmniCameraFrame & frame) override
  {
    (void)frame;
    return false;
  }

  bool publish_omni_result(const OmniNavTelemetry & telemetry) override
  {
    (void)telemetry;
    return false;
  }
};

#endif

}  // namespace

std::unique_ptr<OmniNavBridge> make_omni_nav_bridge(const OmniNavConfig & config)
{
#ifdef AUTO_AIM_WITH_ROS2
  return std::make_unique<Ros2OmniNavBridge>(config);
#else
  return std::make_unique<StubOmniNavBridge>(config);
#endif
}

}  // namespace io
