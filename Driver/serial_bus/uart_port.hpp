#ifndef DRIVER_SERIAL_BUS_UART_PORT_HPP
#define DRIVER_SERIAL_BUS_UART_PORT_HPP

#include <string>

#include "serialPro/serialPro.h"

#include "Driver/serial_bus/protocol.hpp"

namespace io
{

/// serialPro 适配：注册本线帧头/id，打开后后台读。
///
/// 调用方负责串行写入命令，serialPro 在后台线程读取数据并执行回调。
class UartPort : public sp::serialPro<FrameHead, FrameTail>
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
  bool write_command(const GimbalCommand & command);

  /// 由 `GimbalToVision` 欧拉角（度）得到云台到世界的四元数。
  /// 与 `auto_aim_` 一致：`yaw * pitch * roll`（C 板上报 pitch 抬头为负）。
  static Eigen::Quaterniond euler_deg_to_q(float roll_deg, float pitch_deg, float yaw_deg);

  /// 把度制云台帧换成弧度 `GimbalState`。
  static GimbalState make_state(const GimbalToVision & msg);

  /// 把底盘上行帧换成云台系加速度。
  static ChassisState make_chassis_state(const ChassisToVision & msg);
};

}  // namespace io

#endif  // DRIVER_SERIAL_BUS_UART_PORT_HPP
