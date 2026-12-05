#ifndef MODULES_TOPICS_HPP
#define MODULES_TOPICS_HPP

#include <chrono>
#include <list>
#include <optional>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "tact/core/data/timestamp.hpp"

#include "modules/camera/camera_params.hpp"
#include "modules/gimbal_link.hpp"
#include "modules/uart/uart_params.hpp"
#include "modules/uart/protocol.hpp"
#include "modules/armor.hpp"
#include "modules/planner/planner_params.hpp"
#include "modules/target.hpp"
#include "modules/tracker/track_params.hpp"
#include "modules/detector/yolo/detect_params.hpp"

namespace modules
{

/// 相机最新帧 → 检测。
struct CamToDet {};
/// 检测装甲板 → 跟踪。
struct DetToTrack {};
/// 跟踪最新目标 → 规划；规划只当槽读。
struct TrackToPlan {};
/// 规划瞄准点 → 跟踪画图；跟踪不当门铃。
struct PlanToDraw {};
/// 规划命令 → UART；UART 的 InputTrigger 门铃。
struct PlanToUart {};

struct CameraParamsTopic {};
struct DetectParamsTopic {};
struct TrackParamsTopic {};
struct PlannerParamsTopic {};
struct UartParamsTopic {};
/// 云台状态时间表。跟踪按图像时刻插值，规划开火读 latest。
struct GimbalStateTopic {};
/// 底盘加速度时间表。按图像时刻线性插值。
struct ChassisStateTopic {};

/// 相机一帧。`CameraDevice` 发出，`DetectorModule` 接收。
struct ImageFrame
{
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp{};
  int id = 0;
};

/// 检测输出：原图加装甲板列表。跟踪要拿图做重投影。
struct ArmorFrame
{
  ImageFrame image;
  std::list<auto_aim::Armor> armors;
};

/// 跟踪输出：最新目标可为空。规划空目标时不下发。
struct TrackFrame
{
  std::optional<auto_aim::Target> target;
  std::list<auto_aim::Armor> armors;
};

/// 规划画点。`valid` 为假时跟踪不画瞄准点。
struct AimDebug
{
  Eigen::Vector4d xyza{0, 0, 0, 0};
  bool valid = false;
};

/// 把 steady_clock 换成 GlobalBus 用的纳秒时间戳。
inline tact::Timestamp to_ts(std::chrono::steady_clock::time_point t)
{
  return tact::Timestamp(
    std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());
}

}  // namespace modules

#endif  // MODULES_TOPICS_HPP
