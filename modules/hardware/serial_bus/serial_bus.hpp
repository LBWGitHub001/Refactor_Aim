#ifndef IO__SERIAL_BUS_HPP
#define IO__SERIAL_BUS_HPP

#include <chrono>
#include <mutex>
#include <omniscope/omniscope.hpp>
#include <string>
#include <tuple>

#include "../protocol.hpp"
#include "serialPro/serialPro.h"
#include "tools/thread_safe_queue.hpp"
#include "tools/yaml.hpp"

namespace io
{

/// 同一根 UART 上按帧 id 分发，并缓存云台 / 底盘 / 裁判状态供外界读取。
class SerialBus : public sp::serialPro<FrameHead, FrameTail>
{
public:
  /// 从 yaml 读 `com_port`，缺 `baud_rate` 时用 115200。打开后注册回调并后台 `spin`。
  /// @param config_path yaml 路径
  /// @note 打开失败时记日志并 `exit(1)`
  explicit SerialBus(const std::string & config_path);

  /// 停读线程并关串口。
  ~SerialBus();

  /// @return 最近一帧云台模式；读线程写入，调用方线程安全
  GimbalMode getGimbalMode() const;

  /// 先按 `t` 取相邻原始帧，再度→弧度、欧拉→四元数并 slerp。
  /// 回调不做人体系变换。队列可能阻塞到有两帧。
  /// @param t 插值时刻（通常为图像时间）
  /// @return 插值后的云台状态（弧度 / 四元数）
  GimbalState getGimbalState(std::chrono::steady_clock::time_point t) const;

  /// 最新一帧云台状态：不插值、不消费队列。尚无帧时返回零。
  /// @return 度→弧度后的副本；调用方线程安全
  GimbalState getGimbalState() const;

  /// 先按 `t` 取相邻底盘加速度帧并线性插值。队列可能阻塞到有两帧。
  /// @param t 插值时刻（通常为图像时间）
  /// @return 云台系加速度
  ChassisState getChassisState(std::chrono::steady_clock::time_point t) const;

  /// 最新一帧底盘加速度副本（云台系）。尚无帧时返回零。
  /// @return 调用方线程安全
  ChassisState getChassisState() const;

  /// @return 裁判 / 操作手状态副本
  ReferenceState getReferenceState() const;

  /// 8 参数重载：弧度入、度出。`yaw_acc`/`pitch_acc` 忽略。
  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

  /// 已是线协议单位（度）的下行，id `0x81`。
  void send(VisionToGimbal msg);

private:
  std::string port_;
  int baud_ = 115200;

  mutable std::mutex mutex_;
  GimbalMode gimbal_mode_ = GimbalMode::IDLE;
  GimbalToVision latest_gimbal_{};
  ChassisState chassis_state_{};
  ReferenceState reference_state_{};
  mutable tools::ThreadSafeQueue<std::tuple<GimbalToVision, std::chrono::steady_clock::time_point>>
    gimbal_queue_{1000};
  mutable tools::ThreadSafeQueue<std::tuple<ChassisToVision, std::chrono::steady_clock::time_point>>
    chassis_queue_{1000};

  void registerCallbacks();
  void SerializeGimbal(const GimbalToVision & msg);
  void SerializeChassis(const ChassisToVision & msg);
  void SerializeReference(const ReferenceToVision & msg);
  static Eigen::Quaterniond euler_deg_to_q(float roll_deg, float pitch_deg, float yaw_deg);
  static GimbalState make_gimbal_state(
    const GimbalToVision & a, const GimbalToVision & b, double k);
  static ChassisState make_chassis_state(
    const ChassisToVision & a, const ChassisToVision & b, double k);
  static GimbalMode mode_from_wire(uint8_t mode);
};

}  // namespace io

#endif  // IO__SERIAL_BUS_HPP
