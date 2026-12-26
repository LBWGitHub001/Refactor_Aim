#ifndef IO__OMNI_NAV_BRIDGE_HPP
#define IO__OMNI_NAV_BRIDGE_HPP

#include <Eigen/Core>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <vector>

namespace io
{

class USBCamera;

/// 全向感知 <-> 导航 ROS2 转接层配置（占位，待与导航联调确认）。
struct OmniNavConfig
{
  // TODO(nav-protocol): confirm node name, topic names, and QoS profile with navigation team.
  std::string node_name = "omni_nav_bridge";
  std::string camera_topic_prefix = "/omni/camera";
  std::string omni_result_topic = "/omni/nav_telemetry";
  std::string nav_command_topic = "/nav/omni_command";
  std::size_t qos_depth = 10;
};

/// 全向 USB 相机单帧输出载荷（占位，待确认图像编码、camera_info 与 frame_id 约定）。
struct OmniCameraFrame
{
  // TODO(nav-protocol): confirm image encoding, compression, camera_info, and TF frame_id.
  std::string camera_name;  ///< 对齐 USBCamera::device_name，如 "video0"
  cv::Mat image;
  std::chrono::steady_clock::time_point timestamp{};
};

/// 全向感知 -> 导航遥测载荷（占位，待与导航确定最终消息字段与坐标系）。
struct OmniNavTelemetry
{
  // TODO(nav-protocol): confirm target fields, units, coordinate frame, and multi-target schema.
  std::chrono::steady_clock::time_point timestamp{};
  std::string camera_name;
  bool has_target = false;
  std::int32_t target_id = -1;
  double delta_yaw = 0.0;
  double delta_pitch = 0.0;
  double distance = 0.0;
  Eigen::Vector3d target_xyz = Eigen::Vector3d::Zero();
};

/// 导航 -> 全向感知指令载荷（占位，待与导航确定最终指令字段与语义）。
struct NavCommand
{
  // TODO(nav-protocol): confirm command fields, enemy ID encoding, and nav_mode enum values.
  std::chrono::steady_clock::time_point timestamp{};
  bool valid = false;
  std::vector<std::int8_t> invincible_enemy_ids;
  std::vector<std::int8_t> priority_target_ids;
  std::int32_t nav_mode = 0;
};

/// 兼容 ROS2 / 无 ROS2 的全向感知-导航解耦转接接口。
class OmniNavBridge
{
public:
  virtual ~OmniNavBridge() = default;

  // 生命周期
  virtual bool start() = 0;
  virtual void stop() = 0;
  virtual bool is_running() const noexcept = 0;

  // 直接对接 USB 相机模块（io::USBCamera）
  virtual void attach_camera(USBCamera * camera) = 0;
  virtual void attach_cameras(const std::vector<USBCamera *> & cameras) = 0;
  virtual void detach_cameras() = 0;
  virtual std::size_t camera_count() const noexcept = 0;
  virtual bool publish_camera_frame(const OmniCameraFrame & frame) = 0;
  virtual std::size_t poll_and_publish_cameras() = 0;

  // 导航双向通信钩子（具体 ROS2 消息序列化待协议确定后填充）
  virtual bool publish_omni_result(const OmniNavTelemetry & telemetry) = 0;
  virtual std::optional<NavCommand> latest_nav_command() const = 0;
  virtual void set_nav_command_callback(std::function<void(const NavCommand &)> cb) = 0;

  // 配置读取
  virtual const OmniNavConfig & config() const noexcept = 0;
};

std::unique_ptr<OmniNavBridge> make_omni_nav_bridge(const OmniNavConfig & config = {});

}  // namespace io

#endif  // IO__OMNI_NAV_BRIDGE_HPP
