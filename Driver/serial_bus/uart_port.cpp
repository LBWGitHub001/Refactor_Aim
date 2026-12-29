#include "uart_port.hpp"

#include <cmath>
#include <exception>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

static constexpr float DEG2RAD = static_cast<float>(M_PI / 180.0);
static constexpr float RAD2DEG = static_cast<float>(180.0 / M_PI);

namespace io
{

UartPort::UartPort()
{
  registerSetter([](FrameHead & h, int payload_size) {
    h.header = 0xFF;
    h.length = static_cast<uint8_t>(
      static_cast<int>(sizeof(FrameHead)) + payload_size +
      static_cast<int>(sizeof(FrameTail)));
  });
  registerChecker([](const FrameHead & h) -> int {
    constexpr auto min_len = sizeof(FrameHead) + sizeof(FrameTail);
    return (h.header == 0xFF && h.length > min_len) ? 0 : 1;
  });
  // 与 auto_aim_ 一致：校验固定帧尾 0x0d（非 CRC）。
  registerChecker([](const FrameTail & t, const uint8_t *, int) -> int {
    return t.crc8 == 0x0d ? 0 : 1;
  });
  setGetId([](const FrameHead & h) { return static_cast<int>(h.id); });
  setGetLength([](const FrameHead & h) -> size_t {
    const auto min_len = sizeof(FrameHead) + sizeof(FrameTail);
    if (h.length < min_len) {
      return 0;
    }
    return static_cast<size_t>(h.length) - min_len;
  });
  setListenerMaxSize(256);
}

void UartPort::open_and_spin(const std::string & port, int baud)
{
  open(port, baud);
  spin(true);
}

bool UartPort::write_command(const GimbalCommand & command)
{
  (void)command.yaw_acc;
  (void)command.pitch_acc;

  bool control = command.control;
  bool fire = command.fire;
  float yaw = command.yaw;
  float pitch = command.pitch;
  float yaw_vel = command.yaw_vel;
  float pitch_vel = command.pitch_vel;
  float distance = command.distance;
  float yaw0 = command.yaw0;

  const bool finite = std::isfinite(yaw) && std::isfinite(pitch) && std::isfinite(yaw_vel) &&
                      std::isfinite(pitch_vel) && std::isfinite(distance) && std::isfinite(yaw0);
  if (!finite) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("ERROR", "[Uart] non-finite gimbal command detected, zeroing output");
#endif
    control = false;
    fire = false;
    yaw = pitch = yaw_vel = pitch_vel = distance = yaw0 = 0.0f;
  }

  VisionToGimbal msg{};
  msg.success = control ? (fire ? 2 : 1) : 0;
  msg.yaw = yaw * RAD2DEG;
  msg.pitch = pitch * RAD2DEG;
  msg.distance = distance;
  msg.w_yaw = yaw_vel * RAD2DEG;
  msg.w_pitch = pitch_vel * RAD2DEG;
  msg.jmp_time = yaw0 * RAD2DEG;
  msg.target_rate = 40;
  msg.target_number = 1;

  FrameHead head;
  head.header = 0xFF;
  head.id = Send_ID::GimbalCmd;
  try {
    return write(head, msg);
  } catch (const std::exception & e) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("WARN", "[Uart] Failed to write serial: {}", e.what());
#else
    (void)e;
#endif
    return false;
  }
}

Eigen::Quaterniond UartPort::euler_deg_to_q(float roll_deg, float pitch_deg, float yaw_deg)
{
  const double roll_rad = static_cast<double>(roll_deg) * DEG2RAD;
  const double pitch_rad = static_cast<double>(pitch_deg) * DEG2RAD;
  const double yaw_rad = static_cast<double>(yaw_deg) * DEG2RAD;
  // 与 auto_aim_ 一致：C 板上报的 pitch 已按抬头为负给出，直接作为绕 Y 轴的转角，不再取负。
  Eigen::AngleAxisd roll_aa(roll_rad, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd pitch_aa(pitch_rad, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yaw_aa(yaw_rad, Eigen::Vector3d::UnitZ());
  return (yaw_aa * pitch_aa * roll_aa).normalized();
}

GimbalState UartPort::make_state(const GimbalToVision & msg)
{
  GimbalState st;
  if (msg.mode <= static_cast<uint8_t>(GimbalMode::BIG_BUFF)) {
    st.mode = static_cast<GimbalMode>(msg.mode);
  }
  st.yaw = static_cast<float>(static_cast<double>(msg.yaw) * DEG2RAD);
  st.pitch = static_cast<float>(static_cast<double>(msg.pitch) * DEG2RAD);
  st.yaw_vel = 0.0f;
  st.pitch_vel = 0.0f;
  st.bullet_speed = 0.0f;
  st.bullet_count = 0;
  st.q = euler_deg_to_q(msg.roll, msg.pitch, msg.yaw);
  return st;
}

ChassisState UartPort::make_chassis_state(const ChassisToVision & msg)
{
  ChassisState st;
  st.acc_x = msg.acc_x;
  st.acc_y = msg.acc_y;
  st.acc_z = msg.acc_z;
  return st;
}

}  // namespace io
