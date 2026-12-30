#ifndef APPS_OFFLINE_DEBUG_APPLICATION_HPP
#define APPS_OFFLINE_DEBUG_APPLICATION_HPP

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <utility>

#include "modules/armor_detector/armor_detector.h"
#include "modules/armor_tracker/armor_tracker.h"
#include "modules/debug_viz/debug_viz.h"
#include "modules/params/parameters.hpp"
#include "modules/planner/planner.h"
#include "modules/rlog_source/rlog_source.h"
#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"
#include "tact/component/application.hpp"

namespace offline_debug
{

/// 离线命令接收器：替换 `UartTxModule`，接收并计数 `AimCommand`，不打开串口。
struct OfflineCommandSink
: tact::Module<
    modules::Host, tact::Listen<"AimCommand">, tact::InPort<io::GimbalCommand, "AimCommand">>
{
  using Base = tact::Module<
    modules::Host, tact::Listen<"AimCommand">, tact::InPort<io::GimbalCommand, "AimCommand">>;

  explicit OfflineCommandSink(modules::Host & parent) : Base(parent) {}

  void run() override
  {
    const auto * cmd = this->template get<"AimCommand">();
    if (cmd == nullptr) return;
    std::lock_guard<std::mutex> lock(mu_);
    last_cmd_ = *cmd;
    count_.fetch_add(1, std::memory_order_relaxed);
  }

  std::uint64_t count() const { return count_.load(std::memory_order_relaxed); }

  io::GimbalCommand last_command() const
  {
    std::lock_guard<std::mutex> lock(mu_);
    return last_cmd_;
  }

private:
  mutable std::mutex mu_;
  io::GimbalCommand last_cmd_{};
  std::atomic<std::uint64_t> count_{0};
};

using AppBase = tact::Application<
  modules::Parameters, modules::RlogSource, modules::ArmorDetector<>, modules::ArmorTracker,
  modules::PlannerModule<>, OfflineCommandSink, modules::DebugVizModule>;

/// 离线调试应用：用 `RlogSource` 替代真实相机与串口收，`OfflineCommandSink` 替代串口发，
/// 完整复现原始自瞄流水线（检测 -> 跟踪 -> 规划 -> 重投影可视化）。
struct Application : AppBase
{
  explicit Application(
    std::string config_path = "configs/robot.template.yaml",
    modules::RlogReplayOptions replay = {})
  : AppBase(
      tact::componentArgs<modules::Parameters>(std::move(config_path), false),
      tact::componentArgs<modules::RlogSource>(std::move(replay)))
  {
  }
};

}  // namespace offline_debug

#endif  // APPS_OFFLINE_DEBUG_APPLICATION_HPP
