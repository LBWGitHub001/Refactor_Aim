#include "modules/rlog_source/rlog_source.h"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <thread>

#include "tools/yaml.hpp"

namespace modules
{
namespace
{
std::string resolve_rlog_path(const std::string & raw)
{
  if (raw.empty()) return {};
  const std::filesystem::path p(raw);
  if (p.is_absolute() || std::filesystem::exists(p)) {
    return raw;
  }
  return tools::project_path(raw);
}
}  // namespace

RlogReplayProcess::RlogReplayProcess(RlogSource & parent) : Base(parent) {}

void RlogReplayProcess::init()
{
  this->initParam(params);
  this->InitBus(image_bus, gimbal_bus, chassis_bus, reference_bus);

  const auto & table = params.value();
  if (options.path.empty()) {
    options.path = param_or<std::string>(table, "rlog.path", "");
  }
  if (!options.has_speed_override) {
    options.speed = param_or<double>(table, "rlog.speed", options.speed);
  }
  if (!options.has_loop_override) {
    options.loop = param_or<bool>(table, "rlog.loop", options.loop);
  }
  if (options.image_stream.empty()) {
    options.image_stream = param_or<std::string>(table, "rlog.image_stream", "");
  }
  if (options.resize_width <= 0) {
    options.resize_width = param_or<int>(table, "rlog.resize_width", 0);
  }
  if (options.resize_height <= 0) {
    options.resize_height = param_or<int>(table, "rlog.resize_height", 0);
  }

  const std::string resolved = resolve_rlog_path(options.path);
  if (resolved.empty()) {
    return;
  }

  if (!reader.open(resolved)) {
    std::fprintf(stderr, "[RlogSource] Failed to open rlog: %s\n", resolved.c_str());
    return;
  }

  active_stream = reader.select_image_stream(options.image_stream);
  cursor = 0;
  has_started = false;
  has_last_img_ts = false;
  fps_ema = 0.0;
  next_frame_id = 0;
  finished = false;
  {
    std::lock_guard<std::mutex> lock(stats_mu_);
    stats_ = {};
  }

  std::fprintf(
    stderr,
    "[RlogSource] Opened %s (v%d, %zu records, stream='%s', speed=%.2f, loop=%s)\n",
    resolved.c_str(), reader.version(), reader.entries().size(), active_stream.c_str(),
    options.speed, options.loop ? "true" : "false");
}

void RlogSource::init() {}

void RlogSource::run()
{
  if (!replay.is_open()) {
    if (replay.options.auto_stop) {
      this->parent().request_stop();
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return;
  }

  auto frame = replay.step([this] { return this->stopping(); });
  if (frame.has_value()) {
    this->template send<"RawImage">(std::move(*frame));
    return;
  }

  if (replay.finished && !replay.options.loop) {
    // 预留一小段窗口给下游检测/跟踪/规划处理尾帧。
    for (int i = 0; i < 5 && !this->stopping(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (replay.options.auto_stop) {
      this->parent().request_stop();
    }
  }
}

}  // namespace modules
