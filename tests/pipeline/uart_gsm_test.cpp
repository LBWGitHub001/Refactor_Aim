#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include "apps/mpc_debug/application.hpp"

namespace
{
using namespace std::chrono_literals;

/// 用真实串口协议栈读取伪终端，避免以直接写 GSM 的方式绕过 ID 分发。
template <typename Payload>
bool publish(int fd, uint8_t id, const Payload & value)
{
  const io::FrameHead header{0xff, static_cast<uint8_t>(sizeof(Payload) + 4), id};
  std::string frame(reinterpret_cast<const char *>(&header), sizeof(header));
  frame.append(reinterpret_cast<const char *>(&value), sizeof(value));
  frame.push_back(0x0d);
  return write(fd, frame.data(), frame.size()) == static_cast<ssize_t>(frame.size());
}

template <typename Predicate>
bool wait_until(Predicate ready)
{
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!ready()) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::sleep_for(2ms);
  }
  return true;
}

bool check_uart(int fd)
{
  auto params = YAML::LoadFile(std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml");
  params["com_port"] = std::string(ptsname(fd));
  params["yolo_name"] = "none";
  mpc_debug::Application app(YAML::Dump(params));
  app.init();
  auto & tracker = app.getComponent<modules::ArmorTracker>();
  auto & planner = app.getComponent<modules::PlannerModule>();
  auto & uart_rx = app.getComponent<modules::UartRxDevice>();
  if (!publish(fd, 0x14, io::GimbalToVision{1, 0, 0, 90})) return false;
  if (!wait_until([&] { return tracker.process.samples.gimbal.latest() != nullptr; }))
    return false;
  const auto pose = *planner.plan.samples.gimbal.latest();
  if (
    std::abs(pose.yaw - M_PI / 2) > 1e-5 || pose.mode != io::GimbalMode::AUTO_AIM ||
    uart_rx.chassis_bus.latest() || uart_rx.reference_bus.latest())
    return false;

  if (!publish(fd, 0x86, io::ChassisToVision{1, 2, 3})) return false;
  if (!wait_until([&] { return uart_rx.chassis_bus.latest() != nullptr; })) return false;
  if (uart_rx.chassis_bus.value().acc_x != 1) return false;
  if (
    !publish(fd, 0x87, io::ChassisToVision{4, 5, 6}) ||
    !publish(fd, 0x2f, io::ReferenceToVision{1}))
    return false;
  if (!wait_until([&] { return uart_rx.reference_bus.latest() != nullptr; })) return false;
  if (!uart_rx.reference_bus.value().right_down || uart_rx.chassis_bus.value().acc_z != 6)
    return false;

  // 停机命令必须在串口关闭前写出。
  app.request_stop();
  pollfd event{fd, POLLIN, 0};
  uint8_t reply[sizeof(io::FrameHead) + sizeof(io::VisionToGimbal) + sizeof(io::FrameTail)]{};
  return poll(&event, 1, 1000) > 0 && read(fd, reply, sizeof(reply)) == sizeof(reply) &&
         reply[0] == 0xff && reply[1] == sizeof(reply) && reply[2] == 0x81 && reply[3] == 0;
}
}  // namespace

int main()
{
  const int fd = posix_openpt(O_RDWR | O_NOCTTY);
  if (fd < 0 || grantpt(fd) || unlockpt(fd) || !ptsname(fd)) {
    std::perror("无法创建伪终端");
    return 1;
  }
  const bool ok = check_uart(fd);
  close(fd);
  if (!ok) std::fprintf(stderr, "UART ID 分发、GSM 状态或停机帧验证失败\n");
  return ok ? 0 : 1;
}
