#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <mutex>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "Driver/serial_bus/protocol.hpp"
#include "modules/camera/frame.hpp"
#include "modules/memory/chassis_state_memory.hpp"
#include "modules/memory/gimbal_state_memory.hpp"
#include "modules/memory/image_frame_memory.hpp"
#include "modules/params/param_table.hpp"
#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

struct RlogSource;

/// `RlogSource` 回放配置。构造参数中的非空/非默认项优先级高于 YAML `rlog.*`。
struct RlogReplayOptions
{
  std::string path;            ///< `.rlog` 文件路径；为空时回退读取 YAML `rlog.path`
  double speed = 1.0;          ///< 回放倍速：`1.0` 原速，`0.5` 慢放，`<= 0` 全速不等待
  bool loop = false;           ///< 是否循环回放
  std::string image_stream;    ///< 指定图像流名；为空时自动优选 `raw > detect > camera > reprojection`
  int resize_width = 0;        ///< 可选：解码后缩放到标定宽度（需与 height 同时 > 0）
  int resize_height = 0;       ///< 可选：解码后缩放到标定高度（需与 width 同时 > 0）
  bool auto_stop = true;       ///< 非循环模式读到 EOF 时是否自动请求 Application 停机

  bool has_speed_override = false;
  bool has_loop_override = false;
};

enum class RlogRecordKind : std::uint8_t
{
  Json = 0,
  Image = 1,
};

struct RlogIndexEntry
{
  RlogRecordKind kind = RlogRecordKind::Json;
  std::uint64_t ts_ns = 0;
  std::uint64_t payload_off = 0;
  std::uint32_t payload_len = 0;
  std::string stream_name;
};

/// 轻量级 `.rlog`（RLG2 / RLOG）索引式读取器。
/// 只扫描偏移建立索引并按 `(ts_ns, kind)` 稳定排序，按需 seek 读取单条 JSON / JPEG，不爆内存。
class RlogFileReader
{
public:
  static constexpr std::uint32_t kMagicV1 = 0x524C4F47;  // "RLOG" (JSON only)
  static constexpr std::uint32_t kMagicV2 = 0x32474C52;  // "RLG2" (LE, JSON + JPEG)
  static constexpr std::uint8_t kRecJson = 0x00;
  static constexpr std::uint8_t kRecImg = 0x01;

  bool open(const std::string & path)
  {
    close();
    file_.open(path, std::ios::binary);
    if (!file_.is_open()) {
      return false;
    }

    file_.seekg(0, std::ios::end);
    const std::streamoff end_pos = file_.tellg();
    if (end_pos < 4) {
      close();
      return false;
    }
    const std::uint64_t file_size = static_cast<std::uint64_t>(end_pos);
    file_.seekg(0, std::ios::beg);

    std::uint32_t magic = 0;
    if (!read_le(magic)) {
      close();
      return false;
    }
    if (magic == kMagicV1) {
      version_ = 1;
      scan_v1(file_size);
    } else if (magic == kMagicV2) {
      version_ = 2;
      scan_v2(file_size);
    } else {
      close();
      return false;
    }

    // 异步落盘可能使 JSON 与图像乱序；按时间戳稳定排序，且同一时刻 JSON 优先于 Image。
    std::stable_sort(
      entries_.begin(), entries_.end(), [](const RlogIndexEntry & a, const RlogIndexEntry & b) {
        if (a.ts_ns != b.ts_ns) return a.ts_ns < b.ts_ns;
        return static_cast<std::uint8_t>(a.kind) < static_cast<std::uint8_t>(b.kind);
      });

    path_ = path;
    return true;
  }

  void close()
  {
    if (file_.is_open()) {
      file_.close();
    }
    path_.clear();
    version_ = 0;
    entries_.clear();
    streams_.clear();
  }

  bool is_open() const { return file_.is_open(); }
  int version() const { return version_; }
  const std::string & path() const { return path_; }
  const std::vector<RlogIndexEntry> & entries() const { return entries_; }
  const std::vector<std::string> & streams() const { return streams_; }

  std::string select_image_stream(const std::string & preferred) const
  {
    if (!preferred.empty()) {
      return preferred;
    }
    static constexpr std::array<const char *, 4> kPriority = {
      "raw", "detect", "camera", "reprojection"};
    for (const char * name : kPriority) {
      if (std::find(streams_.begin(), streams_.end(), name) != streams_.end()) {
        return name;
      }
    }
    return streams_.empty() ? std::string{} : streams_.front();
  }

  bool read_json(const RlogIndexEntry & entry, nlohmann::json & out)
  {
    if (!file_.is_open() || entry.kind != RlogRecordKind::Json) {
      return false;
    }
    std::string buf(entry.payload_len, '\0');
    file_.clear();
    file_.seekg(static_cast<std::streamoff>(entry.payload_off), std::ios::beg);
    if (!file_.read(buf.data(), static_cast<std::streamsize>(entry.payload_len))) {
      return false;
    }
    try {
      out = nlohmann::json::parse(buf);
      return out.is_object();
    } catch (...) {
      return false;
    }
  }

  bool read_image(const RlogIndexEntry & entry, cv::Mat & out)
  {
    if (!file_.is_open() || entry.kind != RlogRecordKind::Image || entry.payload_len == 0) {
      return false;
    }
    std::vector<std::uint8_t> buf(entry.payload_len);
    file_.clear();
    file_.seekg(static_cast<std::streamoff>(entry.payload_off), std::ios::beg);
    if (!file_.read(
          reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(entry.payload_len))) {
      return false;
    }
    out = cv::imdecode(buf, cv::IMREAD_COLOR);
    return !out.empty();
  }

private:
  template <typename T>
  bool read_le(T & v)
  {
    return static_cast<bool>(
      file_.read(reinterpret_cast<char *>(&v), static_cast<std::streamsize>(sizeof(T))));
  }

  void note_stream(const std::string & name)
  {
    if (name.empty()) return;
    if (std::find(streams_.begin(), streams_.end(), name) == streams_.end()) {
      streams_.push_back(name);
    }
  }

  void scan_v1(std::uint64_t file_size)
  {
    while (true) {
      std::uint64_t ts = 0;
      std::uint32_t len = 0;
      if (!read_le(ts) || !read_le(len)) break;
      const auto pos = file_.tellg();
      if (pos < 0) break;
      const std::uint64_t payload_off = static_cast<std::uint64_t>(pos);
      if (payload_off + len > file_size) break;
      entries_.push_back({RlogRecordKind::Json, ts, payload_off, len, {}});
      file_.seekg(static_cast<std::streamoff>(len), std::ios::cur);
    }
  }

  void scan_v2(std::uint64_t file_size)
  {
    while (true) {
      std::uint8_t type = 0;
      std::uint64_t ts = 0;
      if (!read_le(type) || !read_le(ts)) break;
      if (type == kRecJson) {
        std::uint32_t len = 0;
        if (!read_le(len)) break;
        const auto pos = file_.tellg();
        if (pos < 0) break;
        const std::uint64_t payload_off = static_cast<std::uint64_t>(pos);
        if (payload_off + len > file_size) break;
        entries_.push_back({RlogRecordKind::Json, ts, payload_off, len, {}});
        file_.seekg(static_cast<std::streamoff>(len), std::ios::cur);
      } else if (type == kRecImg) {
        std::uint32_t meta_len = 0;
        if (!read_le(meta_len)) break;
        const auto meta_pos = file_.tellg();
        if (meta_pos < 0 || static_cast<std::uint64_t>(meta_pos) + meta_len > file_size) break;
        std::string meta_str(meta_len, '\0');
        if (!file_.read(meta_str.data(), static_cast<std::streamsize>(meta_len))) break;
        std::string stream_name = "default";
        try {
          const auto meta = nlohmann::json::parse(meta_str);
          if (meta.is_object() && meta.contains("name") && meta["name"].is_string()) {
            stream_name = meta["name"].get<std::string>();
          }
        } catch (...) {
        }
        note_stream(stream_name);

        std::uint32_t jpg_len = 0;
        if (!read_le(jpg_len)) break;
        const auto jpg_pos = file_.tellg();
        if (jpg_pos < 0) break;
        const std::uint64_t payload_off = static_cast<std::uint64_t>(jpg_pos);
        if (payload_off + jpg_len > file_size) break;
        entries_.push_back({RlogRecordKind::Image, ts, payload_off, jpg_len, std::move(stream_name)});
        file_.seekg(static_cast<std::streamoff>(jpg_len), std::ios::cur);
      } else {
        break;
      }
    }
  }

  std::ifstream file_;
  std::string path_;
  int version_ = 0;
  std::vector<RlogIndexEntry> entries_;
  std::vector<std::string> streams_;
};

/// 回放统计快照。
struct RlogReplayStats
{
  std::uint64_t json_count = 0;
  std::uint64_t image_count = 0;
  std::uint64_t gimbal_count = 0;
  std::uint64_t chassis_count = 0;
  std::uint64_t referee_count = 0;
  bool finished = false;
};

/// 按时间推进 `.rlog` 记录并写入 `GimbalPose`、`ChassisState`、`RefereeState`、`ImageFrame` GSM，
/// 命中目标图像流时返回 `ImageFrame` 供父模块经 `RawImage` OutPort 发布。
struct RlogReplayProcess : tact::Process<RlogSource>
{
  using Base = tact::Process<RlogSource>;

  tact::ParamReader params;
  tact::GlobalWrite<ImageFrame, "ImageFrame"> image_bus;
  tact::GlobalWrite<io::GimbalState, "GimbalPose"> gimbal_bus;
  tact::GlobalWrite<io::ChassisState, "ChassisState"> chassis_bus;
  tact::GlobalWrite<io::ReferenceState, "RefereeState"> reference_bus;

  RlogReplayOptions options;
  RlogFileReader reader;
  std::string active_stream;

  std::size_t cursor = 0;
  std::uint64_t first_ts_ns = 0;
  bool has_started = false;
  std::chrono::steady_clock::time_point wall_start{};
  std::chrono::steady_clock::time_point last_img_ts{};
  bool has_last_img_ts = false;
  double fps_ema = 0.0;
  int next_frame_id = 0;
  io::GimbalState last_gimbal{};
  bool finished = false;

  explicit RlogReplayProcess(RlogSource & parent);

  void init() override;

  bool is_open() const { return reader.is_open(); }

  RlogReplayStats stats() const
  {
    std::lock_guard<std::mutex> lock(stats_mu_);
    return stats_;
  }

  /// 推进并回放记录，直到产出下一帧选定图像、到达 EOF 或收到停机请求。
  std::optional<ImageFrame> step(const std::function<bool()> & should_stop = {})
  {
    if (!reader.is_open() || finished) {
      return std::nullopt;
    }

    const auto & entries = reader.entries();
    while (true) {
      if (should_stop && should_stop()) {
        return std::nullopt;
      }
      if (cursor >= entries.size()) {
        if (options.loop && !entries.empty()) {
          cursor = 0;
          has_started = false;
          has_last_img_ts = false;
          continue;
        }
        finished = true;
        {
          std::lock_guard<std::mutex> lock(stats_mu_);
          stats_.finished = true;
        }
        return std::nullopt;
      }

      const RlogIndexEntry & entry = entries[cursor++];
      if (!has_started) {
        first_ts_ns = entry.ts_ns;
        wall_start = std::chrono::steady_clock::now();
        has_started = true;
      }

      const std::uint64_t offset_ns =
        (entry.ts_ns >= first_ts_ns) ? (entry.ts_ns - first_ts_ns) : 0;
      const auto replay_tp = wall_start + std::chrono::nanoseconds(offset_ns);

      if (options.speed > 0.0) {
        const auto wait_ns =
          static_cast<std::int64_t>(static_cast<double>(offset_ns) / options.speed);
        const auto target_wall = wall_start + std::chrono::nanoseconds(wait_ns);
        while (true) {
          if (should_stop && should_stop()) {
            return std::nullopt;
          }
          const auto now = std::chrono::steady_clock::now();
          if (now >= target_wall) break;
          const auto rem = target_wall - now;
          const auto chunk =
            std::min<std::chrono::nanoseconds>(rem, std::chrono::milliseconds(10));
          std::this_thread::sleep_for(chunk);
        }
      }

      if (entry.kind == RlogRecordKind::Json) {
        nlohmann::json obj;
        if (reader.read_json(entry, obj)) {
          publish_json(obj, replay_tp);
        }
        continue;
      }

      if (!active_stream.empty() && entry.stream_name != active_stream) {
        continue;
      }

      cv::Mat img;
      if (!reader.read_image(entry, img)) {
        continue;
      }
      if (options.resize_width > 0 && options.resize_height > 0) {
        if (img.cols != options.resize_width || img.rows != options.resize_height) {
          cv::resize(img, img, cv::Size(options.resize_width, options.resize_height));
        }
      }

      ImageFrame frame;
      frame.id = ++next_frame_id;
      frame.timestamp = replay_tp;
      frame.fps = update_fps(replay_tp);
      frame.img = std::move(img);
      if (image_bus.bound()) {
        image_bus.put(to_ts(frame.timestamp), frame);
      }
      {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.image_count;
      }
      return frame;
    }
  }

private:
  static Eigen::Quaterniond euler_rad_to_q(double roll_rad, double pitch_rad, double yaw_rad)
  {
    // 与 UartPort::euler_deg_to_q / auto_aim_ 一致：pitch 抬头为负，直接作为绕 Y 轴转角。
    Eigen::AngleAxisd roll_aa(roll_rad, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd pitch_aa(pitch_rad, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd yaw_aa(yaw_rad, Eigen::Vector3d::UnitZ());
    return (yaw_aa * pitch_aa * roll_aa).normalized();
  }

  static bool read_num(const nlohmann::json & j, const char * key, double & out)
  {
    const auto it = j.find(key);
    if (it == j.end() || !it->is_number()) return false;
    const double v = it->get<double>();
    if (!std::isfinite(v)) return false;
    out = v;
    return true;
  }

  void publish_json(const nlohmann::json & j, std::chrono::steady_clock::time_point tp)
  {
    {
      std::lock_guard<std::mutex> lock(stats_mu_);
      ++stats_.json_count;
    }

    double v = 0.0;
    const bool has_yaw = read_num(j, "gimbal_yaw", v);
    double p_val = 0.0;
    const bool has_pitch = read_num(j, "gimbal_pitch", p_val);
    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
    const bool has_gimbal_q = read_num(j, "gimbal_qw", qw) && read_num(j, "gimbal_qx", qx) &&
                              read_num(j, "gimbal_qy", qy) && read_num(j, "gimbal_qz", qz);
    const bool has_raw_q = !has_gimbal_q && read_num(j, "q_w", qw) && read_num(j, "q_x", qx) &&
                           read_num(j, "q_y", qy) && read_num(j, "q_z", qz);

    if (has_yaw || has_pitch || has_gimbal_q || has_raw_q) {
      if (has_yaw) last_gimbal.yaw = static_cast<float>(v);
      if (has_pitch) last_gimbal.pitch = static_cast<float>(p_val);
      if (read_num(j, "gimbal_yaw_vel", v)) last_gimbal.yaw_vel = static_cast<float>(v);
      if (read_num(j, "gimbal_pitch_vel", v)) last_gimbal.pitch_vel = static_cast<float>(v);
      if (read_num(j, "bullet_speed", v)) last_gimbal.bullet_speed = static_cast<float>(v);
      if (read_num(j, "bullet_count", v) && v >= 0.0) {
        last_gimbal.bullet_count = static_cast<std::uint16_t>(v);
      }
      if (read_num(j, "gimbal_mode", v)) {
        const int mode_i = static_cast<int>(std::lround(v));
        if (mode_i >= 0 && mode_i <= static_cast<int>(io::GimbalMode::BIG_BUFF)) {
          last_gimbal.mode = static_cast<io::GimbalMode>(mode_i);
        }
      } else {
        last_gimbal.mode = io::GimbalMode::AUTO_AIM;
      }

      if (has_gimbal_q || has_raw_q) {
        const Eigen::Quaterniond q(qw, qx, qy, qz);
        if (q.squaredNorm() > 1e-8) {
          last_gimbal.q = q.normalized();
        }
      } else {
        double roll_rad = 0.0;
        read_num(j, "gimbal_roll", roll_rad);
        last_gimbal.q = euler_rad_to_q(
          roll_rad, static_cast<double>(last_gimbal.pitch),
          static_cast<double>(last_gimbal.yaw));
      }

      if (gimbal_bus.bound()) {
        gimbal_bus.put(to_ts(tp), last_gimbal);
      }
      {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.gimbal_count;
      }
    }

    double ax = 0.0, ay = 0.0, az = 0.0;
    const bool has_ax = read_num(j, "acc_x", ax);
    const bool has_ay = read_num(j, "acc_y", ay);
    const bool has_az = read_num(j, "acc_z", az);
    if (has_ax || has_ay || has_az) {
      io::ChassisState cs{};
      cs.acc_x = static_cast<float>(ax);
      cs.acc_y = static_cast<float>(ay);
      cs.acc_z = static_cast<float>(az);
      if (chassis_bus.bound()) {
        chassis_bus.put(to_ts(tp), cs);
      }
      {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.chassis_count;
      }
    }

    if (const auto it = j.find("right_down"); it != j.end()) {
      bool rd = false;
      if (it->is_boolean()) rd = it->get<bool>();
      else if (it->is_number()) rd = it->get<double>() != 0.0;
      if (reference_bus.bound()) {
        reference_bus.put(to_ts(tp), io::ReferenceState{rd});
      }
      {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.referee_count;
      }
    }
  }

  double update_fps(std::chrono::steady_clock::time_point ts)
  {
    if (has_last_img_ts) {
      const double dt = std::chrono::duration<double>(ts - last_img_ts).count();
      if (dt > 1e-6) {
        const double inst = 1.0 / dt;
        fps_ema = (fps_ema <= 0.0) ? inst : (0.9 * fps_ema + 0.1 * inst);
      }
    }
    last_img_ts = ts;
    has_last_img_ts = true;
    return fps_ema;
  }

  mutable std::mutex stats_mu_;
  RlogReplayStats stats_{};
};

}  // namespace modules
