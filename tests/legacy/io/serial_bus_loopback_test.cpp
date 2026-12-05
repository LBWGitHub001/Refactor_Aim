/// PTY 假 MCU：对比 `io::Gimbal` 与 `io::SerialBus` 的收发正确性、三路 id、大批量耗时与噪声恢复。
///
/// 视觉侧与假 MCU 不要对插。假 MCU 占 PTY master，yaml 的 `com_port` 指向 slave。

#include "io/gimbal/gimbal.hpp"
#include "io/serial_bus/serial_bus.hpp"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include <fmt/core.h>
#include <omniscope/omniscope.hpp>
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

static constexpr float kDeg2Rad = static_cast<float>(M_PI / 180.0);
static constexpr float kRad2Deg = static_cast<float>(180.0 / M_PI);
static constexpr uint8_t kSof = 0xFF;
static constexpr uint8_t kTail = 0x0D;
static constexpr int kBulkFrames = 50000;
static constexpr float kEps = 1e-5f;
/// 插值 / 欧拉还原允许的弧度误差（约 2.9°）。
static constexpr float kQEps = 0.05f;

namespace
{

bool g_ok = true;
std::atomic<int> g_yaml_seq{0};

void fail(const std::string & msg)
{
  fmt::print(stderr, "FAIL: {}\n", msg);
  g_ok = false;
}

bool near(float a, float b, float eps = kEps) { return std::abs(a - b) <= eps; }

/// 与 `SerialBus::euler_deg_to_q` / `Gimbal` 读线程相同：yaw * (-pitch) * roll。
Eigen::Quaterniond expected_q(float roll_deg, float pitch_deg, float yaw_deg)
{
  Eigen::AngleAxisd roll_aa(static_cast<double>(roll_deg) * kDeg2Rad, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd pitch_aa(-static_cast<double>(pitch_deg) * kDeg2Rad, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yaw_aa(static_cast<double>(yaw_deg) * kDeg2Rad, Eigen::Vector3d::UnitZ());
  return (yaw_aa * pitch_aa * roll_aa).normalized();
}

struct Pty
{
  int master = -1;
  std::string slave;
  std::string yaml_path;
};

void set_raw(int fd)
{
  struct termios tio {};
  if (tcgetattr(fd, &tio) != 0) return;
  cfmakeraw(&tio);
  tio.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
  tcsetattr(fd, TCSANOW, &tio);
}

Pty open_pty()
{
  Pty pty;
  pty.master = posix_openpt(O_RDWR | O_NOCTTY);
  if (pty.master < 0) {
    fail("posix_openpt");
    return pty;
  }
  if (grantpt(pty.master) != 0 || unlockpt(pty.master) != 0) {
    fail("grantpt/unlockpt");
    return pty;
  }
  set_raw(pty.master);
  fcntl(pty.master, F_SETFL, fcntl(pty.master, F_GETFL) | O_NONBLOCK);
  const char * name = ptsname(pty.master);
  if (name == nullptr) {
    fail("ptsname");
    return pty;
  }
  pty.slave = name;
  const int seq = g_yaml_seq.fetch_add(1);
  pty.yaml_path = fmt::format("/tmp/serial_bus_loopback_{}_{}.yaml", getpid(), seq);
  std::ofstream out(pty.yaml_path);
  out << "com_port: " << pty.slave << "\n";
  out << "baud_rate: 115200\n";
  out.close();
  return pty;
}

void close_pty(Pty & pty)
{
  if (pty.master >= 0) close(pty.master);
  pty.master = -1;
  if (!pty.yaml_path.empty()) unlink(pty.yaml_path.c_str());
}

template <typename Payload>
std::string pack_frame(uint8_t id, const Payload & payload, uint8_t tail = kTail)
{
  io::FrameHead head;
  head.header = kSof;
  head.length = static_cast<uint8_t>(
    sizeof(io::FrameHead) + sizeof(Payload) + sizeof(io::FrameTail));
  head.id = id;
  io::FrameTail t;
  t.crc8 = tail;
  std::string frame(head.length, '\0');
  memcpy(frame.data(), &head, sizeof(head));
  memcpy(frame.data() + sizeof(head), &payload, sizeof(payload));
  memcpy(frame.data() + sizeof(head) + sizeof(payload), &t, sizeof(t));
  return frame;
}

std::string pack_uplink(const io::GimbalToVision & payload, uint8_t tail = kTail)
{
  return pack_frame(static_cast<uint8_t>(io::Recv_ID::GimbalMsg), payload, tail);
}

io::VisionToGimbal expected_downlink(
  bool control, bool fire, float yaw, float yaw_vel, float pitch, float pitch_vel)
{
  io::VisionToGimbal msg{};
  msg.success = control ? (fire ? 2 : 1) : 0;
  msg.yaw = yaw * kRad2Deg;
  msg.pitch = pitch * kRad2Deg;
  msg.distance = 3.0f;
  msg.w_yaw = yaw_vel * kRad2Deg;
  msg.w_pitch = pitch_vel * kRad2Deg;
  msg.jmp_time = 0.0f;
  msg.target_rate = 20;
  msg.target_number = 0;
  return msg;
}

io::GimbalToVision sample_uplink()
{
  io::GimbalToVision p{};
  p.mode = 1;
  p.roll = 2.5f;
  p.pitch = -8.0f;
  p.yaw = 33.0f;
  return p;
}

io::ChassisToVision sample_chassis()
{
  io::ChassisToVision c{};
  c.acc_x = 0.11f;
  c.acc_y = -0.22f;
  c.acc_z = 9.81f;
  return c;
}

bool write_all(int fd, const std::string & data)
{
  size_t off = 0;
  auto deadline = std::chrono::steady_clock::now() + 2s;
  while (off < data.size()) {
    ssize_t n = write(fd, data.data() + off, data.size() - off);
    if (n > 0) {
      off += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      if (std::chrono::steady_clock::now() > deadline) return false;
      pollfd p{fd, POLLOUT, 0};
      poll(&p, 1, 50);
      continue;
    }
    return false;
  }
  return true;
}

/// 从假 MCU 侧攒下行字节，拆出 id=0x81 的完整帧。
class DownlinkParser
{
public:
  void feed(const uint8_t * data, size_t n) { buf_.insert(buf_.end(), data, data + n); }

  bool pop(io::VisionToGimbal * msg, std::string * raw = nullptr)
  {
    const size_t frame_len =
      sizeof(io::FrameHead) + sizeof(io::VisionToGimbal) + sizeof(io::FrameTail);
    while (buf_.size() >= frame_len) {
      auto it = std::find(buf_.begin(), buf_.end(), kSof);
      if (it == buf_.end()) {
        buf_.clear();
        return false;
      }
      buf_.erase(buf_.begin(), it);
      if (buf_.size() < frame_len) return false;
      io::FrameHead head;
      memcpy(&head, buf_.data(), sizeof(head));
      if (head.header != kSof || head.id != static_cast<uint8_t>(io::Send_ID::GimbalCmd) ||
          head.length != static_cast<uint8_t>(frame_len))
      {
        buf_.erase(buf_.begin());
        continue;
      }
      memcpy(msg, buf_.data() + sizeof(head), sizeof(*msg));
      if (raw != nullptr) {
        *raw = std::string(buf_.begin(), buf_.begin() + static_cast<long>(frame_len));
      }
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(frame_len));
      return true;
    }
    return false;
  }

private:
  std::vector<uint8_t> buf_;
};

void pump_read(int fd, DownlinkParser * parser)
{
  uint8_t tmp[256];
  while (true) {
    ssize_t n = read(fd, tmp, sizeof(tmp));
    if (n <= 0) break;
    parser->feed(tmp, static_cast<size_t>(n));
  }
}

bool check_downlink(const io::VisionToGimbal & got, const io::VisionToGimbal & exp)
{
  if (got.success != exp.success) {
    fail(fmt::format("success {} vs {}", got.success, exp.success));
    return false;
  }
  if (!near(got.yaw, exp.yaw) || !near(got.pitch, exp.pitch)) {
    fail("downlink yaw/pitch");
    return false;
  }
  if (!near(got.w_yaw, exp.w_yaw) || !near(got.w_pitch, exp.w_pitch)) {
    fail("downlink rates");
    return false;
  }
  if (!near(got.distance, exp.distance) || got.target_rate != exp.target_rate) {
    fail("downlink misc");
    return false;
  }
  return true;
}

bool check_q(const Eigen::Quaterniond & got, const io::GimbalToVision & p)
{
  const auto exp = expected_q(p.roll, p.pitch, p.yaw);
  if (got.angularDistance(exp) > kQEps) {
    const auto ypr = tools::eulers(got, 2, 1, 0);
    fail(fmt::format("q yaw {} vs {}", ypr[0], p.yaw * kDeg2Rad));
    return false;
  }
  return true;
}

/// 构造前持续灌 `0x14`，满足 `Gimbal` 构造里对首帧 `q` 的阻塞，以及 `getGimbalState` 要两帧。
std::thread start_uplink_feeder(int master, const io::GimbalToVision & up, std::atomic<bool> * run)
{
  return std::thread([master, up, run]() {
    while (run->load()) {
      write_all(master, pack_uplink(up));
      std::this_thread::sleep_for(2ms);
    }
  });
}

bool wait_gimbal_state(io::Gimbal * vis, const io::GimbalToVision & p, int timeout_ms)
{
  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    auto st = vis->state();
    if (near(st.yaw, p.yaw * kDeg2Rad) && near(st.pitch, p.pitch * kDeg2Rad)) return true;
    std::this_thread::sleep_for(1ms);
  }
  auto st = vis->state();
  fail(fmt::format(
    "timeout gimbal state yaw={} pitch={} expect yaw={} pitch={}", st.yaw, st.pitch,
    p.yaw * kDeg2Rad, p.pitch * kDeg2Rad));
  return false;
}

/// 写三份相同 payload：前两帧进队列后打 `t_mid`，第三帧作为 `front()`，插值得到原值。
/// `getGimbalState` 会 pop，必须保证 `t_mid` 落在两帧新 payload 之间，避免和队列残留插值。
bool wait_bus_state(
  io::SerialBus * vis, int master, const io::GimbalToVision & p, int timeout_ms, double * get_us,
  uint8_t tail = kTail)
{
  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  if (!write_all(master, pack_uplink(p, tail)) || !write_all(master, pack_uplink(p, tail))) {
    fail("bus wait write");
    return false;
  }
  std::this_thread::sleep_for(3ms);
  const auto t_mid = std::chrono::steady_clock::now();
  if (!write_all(master, pack_uplink(p, tail))) {
    fail("bus wait write3");
    return false;
  }
  if (std::chrono::steady_clock::now() > deadline) {
    fail("bus wait timeout before get");
    return false;
  }
  const auto t0 = std::chrono::steady_clock::now();
  auto st = vis->getGimbalState(t_mid);
  if (get_us != nullptr) {
    *get_us += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0)
                 .count();
  }
  if (!near(st.yaw, p.yaw * kDeg2Rad, kQEps) || !near(st.pitch, p.pitch * kDeg2Rad, kQEps)) {
    fail(fmt::format(
      "bus state yaw={} pitch={} expect yaw={} pitch={}", st.yaw, st.pitch, p.yaw * kDeg2Rad,
      p.pitch * kDeg2Rad));
    return false;
  }
  return true;
}

bool test_receive_gimbal()
{
  fmt::print("== gimbal 收 ==\n");
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto up = sample_uplink();
  std::atomic<bool> run{true};
  auto feeder = start_uplink_feeder(pty.master, up, &run);

  bool ok = true;
  {
    io::Gimbal vis(pty.yaml_path);
    if (!wait_gimbal_state(&vis, up, 2000)) ok = false;
    if (vis.mode() != io::GimbalMode::AUTO_AIM) {
      fail("gimbal mode not AUTO_AIM");
      ok = false;
    }
    const auto t = std::chrono::steady_clock::now() - 8ms;
    if (!check_q(vis.q(t), up)) ok = false;
  }
  run = false;
  feeder.join();
  close_pty(pty);
  if (ok) fmt::print("  pass\n");
  return ok;
}

bool test_receive_bus()
{
  fmt::print("== bus 收 ==\n");
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto up = sample_uplink();
  std::atomic<bool> run{true};
  auto feeder = start_uplink_feeder(pty.master, up, &run);

  bool ok = true;
  {
    io::SerialBus vis(pty.yaml_path);
    auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (vis.getGimbalMode() == io::GimbalMode::AUTO_AIM) break;
      std::this_thread::sleep_for(1ms);
    }
    if (vis.getGimbalMode() != io::GimbalMode::AUTO_AIM) {
      fail("bus mode not AUTO_AIM");
      ok = false;
    } else {
      auto latest = vis.getGimbalState();
      if (!near(latest.yaw, up.yaw * kDeg2Rad, kQEps) ||
          !near(latest.pitch, up.pitch * kDeg2Rad, kQEps))
      {
        fail(fmt::format("bus latest yaw={} pitch={}", latest.yaw, latest.pitch));
        ok = false;
      }
      if (!check_q(latest.q, up)) ok = false;
      // 连续相同帧，slerp 仍落在金标准姿态上。
      const auto t = std::chrono::steady_clock::now() - 8ms;
      const auto t0 = std::chrono::steady_clock::now();
      auto st = vis.getGimbalState(t);
      const auto get_us =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
      fmt::print("  getGimbalState {:.1f}us\n", get_us);
      if (!near(st.yaw, up.yaw * kDeg2Rad, kQEps) || !near(st.pitch, up.pitch * kDeg2Rad, kQEps)) {
        fail(fmt::format("bus rx yaw={} pitch={}", st.yaw, st.pitch));
        ok = false;
      }
      if (!check_q(st.q, up)) ok = false;
    }
  }
  run = false;
  feeder.join();
  close_pty(pty);
  if (ok) fmt::print("  pass\n");
  return ok;
}

template <typename Vision>
bool test_send(const char * label, std::string * raw_out)
{
  fmt::print("== {} 发 ==\n", label);
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto up = sample_uplink();
  std::atomic<bool> run{true};
  DownlinkParser parser;
  std::thread feeder([&]() {
    while (run) {
      write_all(pty.master, pack_uplink(up));
      pump_read(pty.master, &parser);
      std::this_thread::sleep_for(2ms);
    }
  });

  const bool control = true;
  const bool fire = false;
  const float yaw = 0.5f;
  const float yaw_vel = 0.1f;
  const float pitch = -0.2f;
  const float pitch_vel = 0.05f;
  auto exp = expected_downlink(control, fire, yaw, yaw_vel, pitch, pitch_vel);

  bool ok = true;
  {
    Vision vis(pty.yaml_path);
    vis.send(control, fire, yaw, yaw_vel, 0, pitch, pitch_vel, 0);
    io::VisionToGimbal got{};
    std::string raw;
    auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
      pump_read(pty.master, &parser);
      if (parser.pop(&got, &raw)) break;
      std::this_thread::sleep_for(2ms);
    }
    if (raw.empty()) {
      fail("no downlink");
      ok = false;
    } else {
      if (static_cast<uint8_t>(raw[0]) != kSof) fail("SOF");
      if (static_cast<uint8_t>(raw[2]) != static_cast<uint8_t>(io::Send_ID::GimbalCmd)) fail("id");
      if (static_cast<uint8_t>(raw[1]) != 31) {
        fail(fmt::format("length {}", static_cast<int>(raw[1])));
      }
      if (!check_downlink(got, exp)) ok = false;
      if (raw_out != nullptr) *raw_out = raw;
    }
  }
  run = false;
  feeder.join();
  close_pty(pty);
  if (ok) fmt::print("  pass\n");
  return ok;
}

bool test_ids_bus()
{
  fmt::print("== bus 三路 id ==\n");
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto up = sample_uplink();
  auto ch = sample_chassis();
  io::ReferenceToVision ref{};
  ref.right_down = 1;

  std::atomic<bool> run{true};
  auto feeder = start_uplink_feeder(pty.master, up, &run);

  bool ok = true;
  {
    io::SerialBus vis(pty.yaml_path);
    auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (vis.getGimbalMode() == io::GimbalMode::AUTO_AIM) break;
      std::this_thread::sleep_for(1ms);
    }
    run = false;
    feeder.join();

    if (!write_all(pty.master, pack_frame(static_cast<uint8_t>(io::Recv_ID::ChassisMsg), ch))) {
      fail("chassis write");
      ok = false;
    }
    if (!write_all(pty.master, pack_frame(static_cast<uint8_t>(io::Recv_ID::ReferenceMsg), ref))) {
      fail("reference write");
      ok = false;
    }
    deadline = std::chrono::steady_clock::now() + 2s;
    bool got_ch = false;
    bool got_ref = false;
    while (std::chrono::steady_clock::now() < deadline) {
      auto cs = vis.getChassisState();
      auto rs = vis.getReferenceState();
      got_ch = near(cs.acc_x, ch.acc_x) && near(cs.acc_y, ch.acc_y) && near(cs.acc_z, ch.acc_z);
      got_ref = rs.right_down;
      if (got_ch && got_ref) break;
      std::this_thread::sleep_for(1ms);
    }
    if (!got_ch) {
      auto cs = vis.getChassisState();
      fail(fmt::format("chassis acc {} {} {}", cs.acc_x, cs.acc_y, cs.acc_z));
      ok = false;
    }
    if (ok) {
      const auto ch_id = static_cast<uint8_t>(io::Recv_ID::ChassisMsg);
      write_all(pty.master, pack_frame(ch_id, ch));
      write_all(pty.master, pack_frame(ch_id, ch));
      std::this_thread::sleep_for(3ms);
      const auto t_mid = std::chrono::steady_clock::now();
      write_all(pty.master, pack_frame(ch_id, ch));
      auto cs_t = vis.getChassisState(t_mid);
      if (!near(cs_t.acc_x, ch.acc_x) || !near(cs_t.acc_y, ch.acc_y) ||
          !near(cs_t.acc_z, ch.acc_z))
      {
        fail(fmt::format("chassis(t) acc {} {} {}", cs_t.acc_x, cs_t.acc_y, cs_t.acc_z));
        ok = false;
      }
    }
    if (!got_ref) {
      fail("reference right_down");
      ok = false;
    }
    if (vis.getGimbalMode() != io::GimbalMode::AUTO_AIM) {
      fail("mode lost after other ids");
      ok = false;
    }
  }
  close_pty(pty);
  if (ok) fmt::print("  pass\n");
  return ok;
}

bool test_ids_gimbal_ignores()
{
  fmt::print("== gimbal 忽略非 0x14 ==\n");
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto boot = sample_uplink();
  std::atomic<bool> run{true};
  auto feeder = start_uplink_feeder(pty.master, boot, &run);

  bool ok = true;
  {
    io::Gimbal vis(pty.yaml_path);
    run = false;
    feeder.join();

    auto ch = sample_chassis();
    io::ReferenceToVision ref{};
    ref.right_down = 1;
    if (!write_all(pty.master, pack_frame(static_cast<uint8_t>(io::Recv_ID::ChassisMsg), ch)) ||
        !write_all(pty.master, pack_frame(static_cast<uint8_t>(io::Recv_ID::ReferenceMsg), ref)))
    {
      fail("gimbal other-id write");
      ok = false;
    }
    io::GimbalToVision last = boot;
    last.yaw = 12.0f;
    last.pitch = 3.0f;
    if (!write_all(pty.master, pack_uplink(last))) {
      fail("gimbal valid after other-id");
      ok = false;
    }
    if (ok && !wait_gimbal_state(&vis, last, 2000)) ok = false;
  }
  close_pty(pty);
  if (ok) fmt::print("  pass\n");
  return ok;
}

void print_bulk(
  const char * label, int frames, int send_count, int tx_seen, double wall_ms, double get_us_sum,
  int get_n)
{
  const double loss = send_count == 0 ? 0.0 : 1.0 - static_cast<double>(tx_seen) / send_count;
  const double get_avg = get_n == 0 ? 0.0 : get_us_sum / get_n;
  fmt::print(
    "  [{}] frames={} send={} got_down={} loss={:.3f} time={:.1f}ms avg={:.3f}ms get_avg={:.1f}us\n",
    label, frames, send_count, tx_seen, loss, wall_ms, wall_ms / frames, get_avg);
}

bool test_bulk_gimbal()
{
  fmt::print("== gimbal 大批量 ==\n");
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto boot = sample_uplink();
  std::atomic<bool> run{true};
  auto feeder = start_uplink_feeder(pty.master, boot, &run);
  DownlinkParser parser;
  int tx_seen = 0;
  int send_count = 0;
  double wall_ms = 0;
  double get_us = 0;
  int get_n = 0;
  {
    io::Gimbal vis(pty.yaml_path);
    run = false;
    feeder.join();

    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kBulkFrames; ++i) {
      io::GimbalToVision p{};
      p.mode = 1;
      p.yaw = static_cast<float>(i) * 0.01f;
      p.pitch = 1.0f;
      p.roll = 0.0f;
      if (!write_all(pty.master, pack_uplink(p))) {
        fail("bulk write uplink");
        close_pty(pty);
        return false;
      }
      if (!wait_gimbal_state(&vis, p, 200)) {
        fail(fmt::format("bulk miss at {}", i));
        close_pty(pty);
        return false;
      }
      const auto g0 = std::chrono::steady_clock::now();
      (void)vis.state();
      get_us +=
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - g0).count();
      ++get_n;
      if (i % 10 == 0) {
        vis.send(true, false, 0.1f, 0, 0, 0, 0, 0);
        ++send_count;
      }
      pump_read(pty.master, &parser);
      io::VisionToGimbal dummy{};
      while (parser.pop(&dummy)) ++tx_seen;
    }
    pump_read(pty.master, &parser);
    io::VisionToGimbal dummy{};
    while (parser.pop(&dummy)) ++tx_seen;
    wall_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  }
  print_bulk("gimbal", kBulkFrames, send_count, tx_seen, wall_ms, get_us, get_n);
  close_pty(pty);
  const double loss = send_count == 0 ? 0.0 : 1.0 - static_cast<double>(tx_seen) / send_count;
  if (loss > 0.01) {
    fail(fmt::format("downlink loss {}", loss));
    return false;
  }
  fmt::print("  pass\n");
  return true;
}

bool test_bulk_bus()
{
  fmt::print("== bus 大批量 ==\n");
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  DownlinkParser parser;
  int tx_seen = 0;
  int send_count = 0;
  double wall_ms = 0;
  double get_us = 0;
  int get_n = 0;
  {
    io::SerialBus vis(pty.yaml_path);
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kBulkFrames; ++i) {
      io::GimbalToVision p{};
      p.mode = 1;
      p.yaw = static_cast<float>(i) * 0.01f;
      p.pitch = 1.0f;
      p.roll = 0.0f;
      if (!wait_bus_state(&vis, pty.master, p, 200, &get_us)) {
        fail(fmt::format("bulk miss at {}", i));
        close_pty(pty);
        return false;
      }
      ++get_n;
      if (i % 10 == 0) {
        vis.send(true, false, 0.1f, 0, 0, 0, 0, 0);
        ++send_count;
      }
      pump_read(pty.master, &parser);
      io::VisionToGimbal dummy{};
      while (parser.pop(&dummy)) ++tx_seen;
    }
    pump_read(pty.master, &parser);
    io::VisionToGimbal dummy{};
    while (parser.pop(&dummy)) ++tx_seen;
    wall_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  }
  print_bulk("bus", kBulkFrames, send_count, tx_seen, wall_ms, get_us, get_n);
  close_pty(pty);
  const double loss = send_count == 0 ? 0.0 : 1.0 - static_cast<double>(tx_seen) / send_count;
  if (loss > 0.01) {
    fail(fmt::format("downlink loss {}", loss));
    return false;
  }
  fmt::print("  pass\n");
  return true;
}

bool test_noise_gimbal()
{
  fmt::print("== gimbal 噪声 ==\n");
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto boot = sample_uplink();
  std::atomic<bool> run{true};
  auto feeder = start_uplink_feeder(pty.master, boot, &run);
  {
    io::Gimbal vis(pty.yaml_path);
    run = false;
    feeder.join();

    auto wrong_id = pack_uplink(boot);
    wrong_id[2] = static_cast<char>(0x22);
    std::string short_bad(8, '\0');
    short_bad[0] = static_cast<char>(kSof);
    short_bad[1] = 8;
    short_bad[2] = static_cast<char>(0x33);
    short_bad[7] = static_cast<char>(kTail);
    const std::vector<std::string> junk = {
      std::string(16, '\x11'),
      wrong_id,
      short_bad,
    };
    for (const auto & j : junk) {
      if (!write_all(pty.master, j)) {
        fail("noise write");
        close_pty(pty);
        return false;
      }
    }
    std::this_thread::sleep_for(20ms);
    io::GimbalToVision last{};
    last.mode = 1;
    last.yaw = 12.0f;
    last.pitch = 3.0f;
    if (!write_all(pty.master, pack_uplink(last))) {
      fail("noise valid write");
      close_pty(pty);
      return false;
    }
    if (!wait_gimbal_state(&vis, last, 2000)) {
      close_pty(pty);
      return false;
    }
  }
  close_pty(pty);
  fmt::print("  pass\n");
  return true;
}

bool test_noise_bus()
{
  fmt::print("== bus 噪声 ==\n");
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto boot = sample_uplink();
  std::atomic<bool> run{true};
  auto feeder = start_uplink_feeder(pty.master, boot, &run);
  {
    io::SerialBus vis(pty.yaml_path);
    auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (vis.getGimbalMode() == io::GimbalMode::AUTO_AIM) break;
      std::this_thread::sleep_for(1ms);
    }
    run = false;
    feeder.join();

    auto wrong_id = pack_uplink(boot);
    wrong_id[2] = static_cast<char>(0x22);
    std::string short_bad(8, '\0');
    short_bad[0] = static_cast<char>(kSof);
    short_bad[1] = 8;
    short_bad[2] = static_cast<char>(0x33);
    short_bad[7] = static_cast<char>(kTail);
    const std::vector<std::string> junk = {
      std::string(16, '\x11'),
      wrong_id,
      short_bad,
    };
    for (const auto & j : junk) {
      if (!write_all(pty.master, j)) {
        fail("noise write");
        close_pty(pty);
        return false;
      }
    }
    std::this_thread::sleep_for(20ms);
    io::GimbalToVision last{};
    last.mode = 1;
    last.yaw = 12.0f;
    last.pitch = 3.0f;
    if (!wait_bus_state(&vis, pty.master, last, 2000, nullptr)) {
      close_pty(pty);
      return false;
    }

    io::GimbalToVision odd = last;
    odd.yaw = 77.0f;
    // serialPro 尾字节 checker 恒 0，非 0x0D 仍应收下。
    if (!wait_bus_state(&vis, pty.master, odd, 2000, nullptr, 0xAB)) {
      fail("SerialBus should accept non-0x0D tail");
      close_pty(pty);
      return false;
    }
  }
  close_pty(pty);
  fmt::print("  pass\n");
  return true;
}

}  // namespace

int main()
{
  setvbuf(stdout, nullptr, _IONBF, 0);
  omniscope::init(tools::project_path("configs/sentry.yaml"));

  test_receive_gimbal();
  test_receive_bus();

  std::string gimbal_tx;
  std::string bus_tx;
  test_send<io::Gimbal>("gimbal", &gimbal_tx);
  test_send<io::SerialBus>("bus", &bus_tx);
  if (!gimbal_tx.empty() && !bus_tx.empty() && gimbal_tx != bus_tx) {
    fail(fmt::format("tx bytes differ len {} vs {}", gimbal_tx.size(), bus_tx.size()));
  } else if (!gimbal_tx.empty() && gimbal_tx == bus_tx) {
    fmt::print("== tx 逐字节相同 ({} B) ==\n", gimbal_tx.size());
  }

  test_ids_bus();
  test_ids_gimbal_ignores();

  test_bulk_gimbal();
  test_bulk_bus();

  test_noise_gimbal();
  test_noise_bus();

  omniscope::shutdown();
  if (!g_ok) return 1;
  fmt::print("ALL PASS\n");
  return 0;
}
