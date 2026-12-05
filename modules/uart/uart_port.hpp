#ifndef MODULES_UART_UART_PORT_HPP
#define MODULES_UART_UART_PORT_HPP

#include <chrono>
#include <string>
#include <tuple>

#include "serialPro/serialPro.h"

#include "modules/gimbal_link.hpp"
#include "modules/uart/protocol.hpp"
#include "tools/thread_safe_queue.hpp"

namespace modules
{

/// serialPro 适配：注册本线帧头/id，打开后后台读。
///
/// 不公开继承给 TacT Module。写命令在 UART 框架线程，读循环在 serialPro 自持线程。
class UartPort : public sp::serialPro<io::FrameHead, io::FrameTail>
{
 public:
  /// 只配检查器和组帧，不打开设备。
  UartPort();

  /// 打开串口并 `spin(true)` 起读线程。
  ///
  /// @param port 设备路径，如 `/dev/ttyACM0`
  /// @param baud 波特率，缺省 115200
  /// @throws sp::SerialException 打不开设备
  void open_and_spin(const std::string & port, int baud);

  /// 把弧度命令编成 `VisionToGimbal` 后按 id `0x81` 写出。
  ///
  /// @param command 规划给出的弧度命令；加速度字段忽略
  /// @return 底层 `writeBytes` 成功则为真
  bool write_command(const io::GimbalCommand & command);

  /// 由 `GimbalToVision` 欧拉角（度）得到云台到世界的四元数。
  /// 与源程序相同：`yaw * (-pitch) * roll`。
  static Eigen::Quaterniond euler_deg_to_q(float roll_deg, float pitch_deg, float yaw_deg);

  /// 把度制云台帧换成弧度 `GimbalState`。
  static io::GimbalState make_state(const io::GimbalToVision & msg);

  /// 弹出直到 `t` 落在相邻两帧之间，再 slerp。队列不足两帧时阻塞。
  ///
  /// @param queue 读线程写入的度制帧
  /// @param t 通常是图像时刻
  /// @return 插值后的云台到世界四元数
  static Eigen::Quaterniond interpolate_q(
    tools::ThreadSafeQueue<std::tuple<io::GimbalToVision, std::chrono::steady_clock::time_point>> &
      queue,
    std::chrono::steady_clock::time_point t);
};

}  // namespace modules

#endif  // MODULES_UART_UART_PORT_HPP
