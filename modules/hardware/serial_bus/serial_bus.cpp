#include "serial_bus.hpp"

#include <cmath>
#include <cstdlib>

#include "tools/math_tools.hpp"

static constexpr float DEG2RAD = static_cast<float>(M_PI / 180.0);
static constexpr float RAD2DEG = static_cast<float>(180.0 / M_PI);

namespace
{

/// 从队列弹出直到 `t` 落在相邻两帧之间（或早于第一帧）。可能阻塞到有两帧。
template <typename Msg>
std::tuple<Msg, Msg, double> pop_bracket(
  tools::ThreadSafeQueue<std::tuple<Msg, std::chrono::steady_clock::time_point>> & q,
  std::chrono::steady_clock::time_point t)
{
  while (true) {
    auto [msg_a, t_a] = q.pop();
    auto [msg_b, t_b] = q.front();
    const auto t_ab = tools::delta_time(t_a, t_b);
    const auto t_ac = tools::delta_time(t_a, t);
    const double k = t_ac / t_ab;
    if (t < t_a) {
      return {msg_a, msg_b, k};
    }
    if (t_a < t && t <= t_b) {
      return {msg_a, msg_b, k};
    }
  }
}

}  // namespace

namespace io
{

SerialBus::SerialBus(const std::string & config_path)
{
  auto yaml = tools::load(config_path);

  registerSetter([](FrameHead & h, int payload_size) {
    h.header = 0xFF;
    h.length = static_cast<uint8_t>(
      static_cast<int>(sizeof(FrameHead)) + payload_size + static_cast<int>(sizeof(FrameTail)));
  });

  registerChecker([](const FrameHead & h) -> int { return h.header == 0xFF ? 0 : 1; });
  // 空 checker 时 Listener 的结果未初始化。恒返回 0，不是 CRC 校验。
  registerChecker([](const FrameTail &, const uint8_t *, int) -> int { return 0; });

  setGetId([](const FrameHead & h) { return static_cast<int>(h.id); });
  setGetLength([](const FrameHead & h) -> size_t {
    const auto min_len = sizeof(FrameHead) + sizeof(FrameTail);
    if (h.length < min_len) return 0;
    return static_cast<size_t>(h.length) - min_len;
  });
  setListenerMaxSize(256);

  port_ = tools::read<std::string>(yaml, "com_port");
  // 现网 yaml 只有 com_port，缺 baud_rate 时与旧 Gimbal 一致用 115200。
  baud_ = yaml["baud_rate"] ? yaml["baud_rate"].as<int>() : 115200;
  try {
    open(port_, baud_);
  } catch (const std::exception & e) {
    omniscope::log("ERROR", "[SerialBus] Failed to open serial: {}", e.what());
    exit(1);
  }

  registerCallbacks();
  // serialPro 自带读线程；open() 不会置 running，spin(true) 才会。
  spin(true);
}

SerialBus::~SerialBus() { close(); }

GimbalMode SerialBus::getGimbalMode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return gimbal_mode_;
}

GimbalState SerialBus::getGimbalState(std::chrono::steady_clock::time_point t) const
{
  auto [a, b, k] = pop_bracket(gimbal_queue_, t);
  return make_gimbal_state(a, b, k);
}

GimbalState SerialBus::getGimbalState() const
{
  GimbalToVision msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg = latest_gimbal_;
  }
  return make_gimbal_state(msg, msg, 0.0);
}

ChassisState SerialBus::getChassisState(std::chrono::steady_clock::time_point t) const
{
  auto [a, b, k] = pop_bracket(chassis_queue_, t);
  return make_chassis_state(a, b, k);
}

Eigen::Quaterniond SerialBus::euler_deg_to_q(float roll_deg, float pitch_deg, float yaw_deg)
{
  const double roll_rad = static_cast<double>(roll_deg) * DEG2RAD;
  const double pitch_rad = static_cast<double>(pitch_deg) * DEG2RAD;
  const double yaw_rad = static_cast<double>(yaw_deg) * DEG2RAD;
  Eigen::AngleAxisd roll_aa(roll_rad, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd pitch_aa(-pitch_rad, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yaw_aa(yaw_rad, Eigen::Vector3d::UnitZ());
  return (yaw_aa * pitch_aa * roll_aa).normalized();
}

GimbalState SerialBus::make_gimbal_state(
  const GimbalToVision & a, const GimbalToVision & b, double k)
{
  const auto q_a = euler_deg_to_q(a.roll, a.pitch, a.yaw);
  const auto q_b = euler_deg_to_q(b.roll, b.pitch, b.yaw);
  GimbalState st;
  st.yaw = static_cast<float>((a.yaw + k * (b.yaw - a.yaw)) * DEG2RAD);
  st.pitch = static_cast<float>((a.pitch + k * (b.pitch - a.pitch)) * DEG2RAD);
  st.yaw_vel = 0.0f;
  st.pitch_vel = 0.0f;
  st.bullet_speed = 0.0f;
  st.bullet_count = 0;
  st.q = q_a.slerp(k, q_b).normalized();
  return st;
}

ChassisState SerialBus::make_chassis_state(
  const ChassisToVision & a, const ChassisToVision & b, double k)
{
  ChassisState st;
  st.acc_x = static_cast<float>(a.acc_x + k * (b.acc_x - a.acc_x));
  st.acc_y = static_cast<float>(a.acc_y + k * (b.acc_y - a.acc_y));
  st.acc_z = static_cast<float>(a.acc_z + k * (b.acc_z - a.acc_z));
  return st;
}

GimbalMode SerialBus::mode_from_wire(uint8_t mode)
{
  switch (mode) {
    case 0:
      return GimbalMode::IDLE;
    case 1:
      return GimbalMode::AUTO_AIM;
    case 2:
      return GimbalMode::SMALL_BUFF;
    case 3:
      return GimbalMode::BIG_BUFF;
    default:
      return GimbalMode::IDLE;
  }
}

ChassisState SerialBus::getChassisState() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return chassis_state_;
}

ReferenceState SerialBus::getReferenceState() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return reference_state_;
}

void SerialBus::registerCallbacks()
{
  registerCallback(Recv_ID::GimbalMsg, [this](const GimbalToVision & msg) {
    SerializeGimbal(msg);
  });
  // 新旧固件只需发送其中一种 ID，共用同一条带时间戳的底盘采样队列。
  const auto receive_chassis = [this](const ChassisToVision & msg) { SerializeChassis(msg); };
  registerCallback(Recv_ID::ChassisAccMsg, receive_chassis);
  registerCallback(Recv_ID::ChassisMsg, receive_chassis);
  registerCallback(Recv_ID::ReferenceMsg, [this](const ReferenceToVision & msg) {
    SerializeReference(msg);
  });
}

void SerialBus::SerializeGimbal(const GimbalToVision & msg)
{
  // 读线程只入队原始度制帧，变换放到 getter。
  gimbal_queue_.push({msg, std::chrono::steady_clock::now()});
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_gimbal_ = msg;
    gimbal_mode_ = mode_from_wire(msg.mode);
  }
}

void SerialBus::SerializeChassis(const ChassisToVision & msg)
{
  chassis_queue_.push({msg, std::chrono::steady_clock::now()});
  std::lock_guard<std::mutex> lock(mutex_);
  chassis_state_.acc_x = msg.acc_x;
  chassis_state_.acc_y = msg.acc_y;
  chassis_state_.acc_z = msg.acc_z;
}

void SerialBus::SerializeReference(const ReferenceToVision & msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  reference_state_.right_down = (msg.right_down != 0);
}

void SerialBus::send(VisionToGimbal msg)
{
  FrameHead head;
  head.header = 0xFF;
  head.id = Send_ID::GimbalCmd;
  try {
    if (!write(head, msg)) {
      omniscope::log("WARN", "[SerialBus] Failed to write serial");
    }
  } catch (const std::exception & e) {
    omniscope::log("WARN", "[SerialBus] Failed to write serial: {}", e.what());
  }
}

// yaw/pitch/yaw_vel/pitch_vel 单位为 rad，转换为度后发送
// yaw_acc/pitch_acc 新协议无对应字段，忽略
void SerialBus::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  (void)yaw_acc;
  (void)pitch_acc;

  VisionToGimbal msg{};
  msg.success = control ? (fire ? 2 : 1) : 0;
  msg.yaw = yaw * RAD2DEG;
  msg.pitch = pitch * RAD2DEG;
  msg.distance = 3.0f;
  msg.w_yaw = yaw_vel * RAD2DEG;
  msg.w_pitch = pitch_vel * RAD2DEG;
  msg.jmp_time = 0.0f;
  msg.target_rate = 20;
  msg.target_number = 0;
  send(msg);
}

}  // namespace io
