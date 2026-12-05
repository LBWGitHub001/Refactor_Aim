#include "uart_port.hpp"

#include <cmath>
#include <exception>

#include "tools/math_tools.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

static constexpr float DEG2RAD = static_cast<float>(M_PI / 180.0);
static constexpr float RAD2DEG = static_cast<float>(180.0 / M_PI);

namespace modules
{

UartPort::UartPort()
{
  registerSetter([](io::FrameHead & h, int payload_size) {
    h.header = 0xFF;
    h.length = static_cast<uint8_t>(
      static_cast<int>(sizeof(io::FrameHead)) + payload_size +
      static_cast<int>(sizeof(io::FrameTail)));
  });
  registerChecker([](const io::FrameHead & h) -> int { return h.header == 0xFF ? 0 : 1; });
  // 空 checker 时 Listener 结果未初始化。恒返回 0，与源 SerialBus 一样不是 CRC。
  registerChecker([](const io::FrameTail &, const uint8_t *, int) -> int { return 0; });
  setGetId([](const io::FrameHead & h) { return static_cast<int>(h.id); });
  setGetLength([](const io::FrameHead & h) -> size_t {
    const auto min_len = sizeof(io::FrameHead) + sizeof(io::FrameTail);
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

bool UartPort::write_command(const io::GimbalCommand & command)
{
  (void)command.yaw_acc;
  (void)command.pitch_acc;

  io::VisionToGimbal msg{};
  msg.success = command.control ? (command.fire ? 2 : 1) : 0;
  msg.yaw = command.yaw * RAD2DEG;
  msg.pitch = command.pitch * RAD2DEG;
  msg.distance = 3.0f;
  msg.w_yaw = command.yaw_vel * RAD2DEG;
  msg.w_pitch = command.pitch_vel * RAD2DEG;
  msg.jmp_time = 0.0f;
  msg.target_rate = 20;
  msg.target_number = 0;

  io::FrameHead head;
  head.header = 0xFF;
  head.id = io::Send_ID::GimbalCmd;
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
  Eigen::AngleAxisd roll_aa(roll_rad, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd pitch_aa(-pitch_rad, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yaw_aa(yaw_rad, Eigen::Vector3d::UnitZ());
  return (yaw_aa * pitch_aa * roll_aa).normalized();
}

io::GimbalState UartPort::make_state(const io::GimbalToVision & msg)
{
  io::GimbalState st;
  st.yaw = static_cast<float>(static_cast<double>(msg.yaw) * DEG2RAD);
  st.pitch = static_cast<float>(static_cast<double>(msg.pitch) * DEG2RAD);
  st.yaw_vel = 0.0f;
  st.pitch_vel = 0.0f;
  st.bullet_speed = 0.0f;
  st.bullet_count = 0;
  st.q = euler_deg_to_q(msg.roll, msg.pitch, msg.yaw);
  return st;
}

Eigen::Quaterniond UartPort::interpolate_q(
  tools::ThreadSafeQueue<std::tuple<io::GimbalToVision, std::chrono::steady_clock::time_point>> &
    queue,
  std::chrono::steady_clock::time_point t)
{
  while (true) {
    auto [msg_a, t_a] = queue.pop();
    auto [msg_b, t_b] = queue.front();
    const auto t_ab = tools::delta_time(t_a, t_b);
    const auto t_ac = tools::delta_time(t_a, t);
    const double k = t_ac / t_ab;
    const Eigen::Quaterniond q_a = euler_deg_to_q(msg_a.roll, msg_a.pitch, msg_a.yaw);
    const Eigen::Quaterniond q_b = euler_deg_to_q(msg_b.roll, msg_b.pitch, msg_b.yaw);
    const Eigen::Quaterniond q_c = q_a.slerp(k, q_b).normalized();
    if (t < t_a) {
      return q_c;
    }
    if (t_a < t && t <= t_b) {
      return q_c;
    }
  }
}

}  // namespace modules
