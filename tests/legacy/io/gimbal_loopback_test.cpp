#include "io/gimbal/gimbal.hpp"
#include "io/gimbal/new_gimbal.hpp"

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
static constexpr uint8_t kRxId = 0x14;
static constexpr uint8_t kTxId = 0x81;
static constexpr uint8_t kTail = 0x0D;
static constexpr int kBulkFrames = 50000;
static constexpr float kEps = 1e-5f;

namespace
{

bool g_ok = true;

void fail(const std::string & msg)
{
  fmt::print(stderr, "FAIL: {}\n", msg);
  g_ok = false;
}

bool near(float a, float b) { return std::abs(a - b) <= kEps; }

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
  pty.yaml_path = fmt::format("/tmp/gimbal_loopback_{}.yaml", getpid());
  std::ofstream out(pty.yaml_path);
  out << "com_port: " << pty.slave << "\n";
  out.close();
  return pty;
}

void close_pty(Pty & pty)
{
  if (pty.master >= 0) close(pty.master);
  pty.master = -1;
  if (!pty.yaml_path.empty()) unlink(pty.yaml_path.c_str());
}

std::string pack_uplink(const io::GimbalToVision & payload, uint8_t tail = kTail)
{
  io::FrameHead head;
  head.header = kSof;
  head.length = static_cast<uint8_t>(
    sizeof(io::FrameHead) + sizeof(io::GimbalToVision) + sizeof(io::FrameTail));
  head.id = kRxId;
  io::FrameTail t;
  t.crc8 = tail;
  std::string frame(head.length, '\0');
  memcpy(frame.data(), &head, sizeof(head));
  memcpy(frame.data() + sizeof(head), &payload, sizeof(payload));
  memcpy(frame.data() + sizeof(head) + sizeof(payload), &t, sizeof(t));
  return frame;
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
  p.acc_x = 0.11f;
  p.acc_y = -0.22f;
  p.acc_z = 9.81f;
  return p;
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
      if (head.header != kSof || head.id != kTxId || head.length != static_cast<uint8_t>(frame_len)) {
        buf_.erase(buf_.begin());
        continue;
      }
      memcpy(msg, buf_.data() + sizeof(head), sizeof(*msg));
      if (raw != nullptr) *raw = std::string(buf_.begin(), buf_.begin() + static_cast<long>(frame_len));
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

template <typename Vision>
bool wait_state(Vision * vis, const io::GimbalToVision & p, int timeout_ms)
{
  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    auto st = vis->state();
    if (near(st.yaw, p.yaw * kDeg2Rad) && near(st.acc_x, p.acc_x)) return true;
    std::this_thread::sleep_for(1ms);
  }
  auto st = vis->state();
  fail(fmt::format(
    "timeout state yaw={} acc_x={} expect yaw={} acc_x={}", st.yaw, st.acc_x, p.yaw * kDeg2Rad,
    p.acc_x));
  return false;
}

template <typename Vision>
bool test_receive(const char * label)
{
  fmt::print("== {} 收 ==\n", label);
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto up = sample_uplink();
  std::atomic<bool> run{true};
  std::thread feeder([&]() {
    while (run) {
      write_all(pty.master, pack_uplink(up));
      std::this_thread::sleep_for(2ms);
    }
  });

  bool ok = true;
  {
    Vision vis(pty.yaml_path);
    if (!wait_state(&vis, up, 2000)) ok = false;
    if (vis.mode() != io::GimbalMode::AUTO_AIM) {
      fail("mode not AUTO_AIM");
      ok = false;
    }
    auto t = std::chrono::steady_clock::now() - 8ms;
    auto q = vis.q(t);
    auto ypr = tools::eulers(q, 2, 1, 0);
    if (std::abs(static_cast<float>(ypr[0]) - up.yaw * kDeg2Rad) > 0.05f) {
      fail(fmt::format("q yaw {} vs {}", ypr[0], up.yaw * kDeg2Rad));
      ok = false;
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
      if (static_cast<uint8_t>(raw[2]) != kTxId) fail("id");
      if (static_cast<uint8_t>(raw[1]) != 31) fail(fmt::format("length {}", static_cast<int>(raw[1])));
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

template <typename Vision>
bool test_bulk(const char * label)
{
  fmt::print("== {} 大批量 ==\n", label);
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto boot = sample_uplink();
  std::atomic<bool> run{true};
  std::thread feeder([&]() {
    while (run) {
      write_all(pty.master, pack_uplink(boot));
      std::this_thread::sleep_for(2ms);
    }
  });
  DownlinkParser parser;
  int tx_seen = 0;
  int send_count = 0;
  double ms = 0;
  {
  Vision vis(pty.yaml_path);
  run = false;
  feeder.join();

  auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < kBulkFrames; ++i) {
    io::GimbalToVision p{};
    p.mode = 1;
    p.yaw = static_cast<float>(i) * 0.01f;
    p.pitch = 1.0f;
    p.acc_x = static_cast<float>(i);
    p.acc_y = 0;
    p.acc_z = 9.8f;
    if (!write_all(pty.master, pack_uplink(p))) {
      fail("bulk write uplink");
      close_pty(pty);
      return false;
    }
    if (!wait_state(&vis, p, 200)) {
      fail(fmt::format("bulk miss at {}", i));
      close_pty(pty);
      return false;
    }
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

  ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  }
  const double loss = send_count == 0 ? 0.0 : 1.0 - static_cast<double>(tx_seen) / send_count;
  fmt::print(
    "  frames={} send={} got_down={} loss={:.3f} time={:.1f}ms avg={:.3f}ms\n", kBulkFrames,
    send_count, tx_seen, loss, ms, ms / kBulkFrames);
  close_pty(pty);
  if (loss > 0.01) {
    fail(fmt::format("downlink loss {}", loss));
    return false;
  }
  fmt::print("  pass\n");
  return true;
}

template <typename Vision>
bool test_noise(const char * label, bool accept_bad_tail)
{
  fmt::print("== {} 噪声 ==\n", label);
  Pty pty = open_pty();
  if (pty.master < 0) return false;
  auto boot = sample_uplink();
  std::atomic<bool> run{true};
  std::thread feeder([&]() {
    while (run) {
      write_all(pty.master, pack_uplink(boot));
      std::this_thread::sleep_for(2ms);
    }
  });
  {
  Vision vis(pty.yaml_path);
  run = false;
  feeder.join();

  // 垃圾必须是完整短帧或无 SOF：单独 0xFF 再跟 length=255 会让旧 Gimbal 阻塞等 payload。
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

  io::GimbalToVision last{};
  last.mode = 1;
  last.yaw = 12.0f;
  last.pitch = 3.0f;
  last.acc_x = 4.0f;
  last.acc_y = 5.0f;
  last.acc_z = 6.0f;
  for (const auto & j : junk) {
    if (!write_all(pty.master, j)) {
      fail("noise write");
      close_pty(pty);
      return false;
    }
  }
  std::this_thread::sleep_for(20ms);
  if (!write_all(pty.master, pack_uplink(last))) {
    fail("noise valid write");
    close_pty(pty);
    return false;
  }
  if (!wait_state(&vis, last, 2000)) {
    close_pty(pty);
    return false;
  }

  if (accept_bad_tail) {
    io::GimbalToVision odd = last;
    odd.yaw = 77.0f;
    odd.acc_x = 1.5f;
    if (!write_all(pty.master, pack_uplink(odd, 0xAB))) {
      fail("bad tail write");
      close_pty(pty);
      return false;
    }
    if (!wait_state(&vis, odd, 2000)) {
      fail("NewGimbal should accept non-0x0D tail");
      close_pty(pty);
      return false;
    }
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

  test_receive<io::Gimbal>("gimbal");
  test_receive<io::NewGimbal>("new");

  std::string gimbal_tx;
  std::string new_tx;
  test_send<io::Gimbal>("gimbal", &gimbal_tx);
  test_send<io::NewGimbal>("new", &new_tx);
  if (!gimbal_tx.empty() && !new_tx.empty() && gimbal_tx != new_tx) {
    fail(fmt::format("tx bytes differ len {} vs {}", gimbal_tx.size(), new_tx.size()));
  } else if (!gimbal_tx.empty() && gimbal_tx == new_tx) {
    fmt::print("== tx 逐字节相同 ({} B) ==\n", gimbal_tx.size());
  }

  test_bulk<io::Gimbal>("gimbal");
  test_bulk<io::NewGimbal>("new");

  test_noise<io::Gimbal>("gimbal", false);
  test_noise<io::NewGimbal>("new", true);

  omniscope::shutdown();
  if (!g_ok) return 1;
  fmt::print("ALL PASS\n");
  return 0;
}
