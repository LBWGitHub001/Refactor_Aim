#ifndef MODULES_PARAMS_PARAMETERS_HPP
#define MODULES_PARAMS_PARAMETERS_HPP

#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "modules/params/assemble.hpp"
#endif
#include "modules/params/param_store.hpp"
#include "modules/params/param_table.hpp"
#include "modules/tact.hpp"
#include "tools/yaml.hpp"

namespace modules
{

#ifdef AUTO_AIM_WITH_OMNISCOPE
/// 按当前键类型把 JSON 标量转成 `ParameterValue`。数组键不能热改。
///
/// @param current 表里该键现有值，决定目标类型
/// @param value OmniScope 下发的 JSON 标量
/// @return 与 `current` 同型的新值
/// @throws nlohmann::json::exception JSON 类型对不上
/// @throws std::runtime_error 整数键收到非整数，或键是数组
inline tact::ParameterValue json_to_param(
  const tact::ParameterValue & current, const nlohmann::json & value)
{
  return std::visit(
    [&](const auto & held) -> tact::ParameterValue {
      using T = std::decay_t<decltype(held)>;
      if constexpr (std::is_same_v<T, bool>) {
        return value.get<bool>();
      } else if constexpr (std::is_same_v<T, int>) {
        if (value.is_number_integer()) return value.get<int>();
        const auto n = value.get<double>();
        if (n != static_cast<double>(static_cast<int>(n))) {
          throw std::runtime_error("整数参数收到非整数");
        }
        return static_cast<int>(n);
      } else if constexpr (std::is_same_v<T, double>) {
        return value.get<double>();
      } else if constexpr (std::is_same_v<T, std::string>) {
        return value.get<std::string>();
      } else {
        throw std::runtime_error("运行期不能改数组参数");
      }
    },
    current);
}

inline std::string json_to_yaml_scalar(const nlohmann::json & value)
{
  if (value.is_boolean()) return value.get<bool>() ? "true" : "false";
  if (value.is_number_integer()) return std::to_string(value.get<long long>());
  if (value.is_number_unsigned()) return std::to_string(value.get<unsigned long long>());
  if (value.is_number_float()) return value.dump();
  if (value.is_string()) return value.dump();
  return value.dump();
}
#endif

/// 启动时读一次 YAML，展平后写入 `ParamTopic`。
///
/// 文件路径显式展开 `~/` 并相对工程根解析。
/// 在线运行（`strict_validate = true`）对照 `configs/robot.template.yaml` 执行严格零兜底校验；
/// 链接 OmniScope 时每拍消费 `{"param","value"}`，内存立即生效并通过后台线程 **500ms 防抖** 持久化写回。
struct Parameters : tact::Parameter<Host>
{
  /// @param app 装配根，声明顺序必须在消费者之前
  /// @param source 配置文件路径，或带换行的 YAML 文本
  /// @param strict_validate 是否在运行时对照唯一规范模板执行严格零兜底校验
  explicit Parameters(Host & app, std::string source, bool strict_validate = true)
  : tact::Parameter<Host>(app, resolve(source)),
    is_file_(source.find('\n') == std::string::npos),
    strict_validate_(strict_validate && is_file_),
    resolved_path_(is_file_ ? resolve(source) : std::string{})
  {
  }

  ~Parameters() override { stop_persist_thread(); }

  void init() override
  {
    if (is_file_) {
      std::fprintf(stderr, "[Parameters] Using config: %s\n", resolved_path_.c_str());
    }
#ifdef AUTO_AIM_RUNTIME
    if (strict_validate_) {
      const auto rep =
        param_store::validate_against_template(resolved_path_, tools::default_template_path());
      if (!rep.ok) {
        std::fprintf(
          stderr, "[Parameters] Config validation FAILED (%s):\n%s", resolved_path_.c_str(),
          rep.to_human_string().c_str());
        std::exit(1);
      }
    }
#endif
    tact::Parameter<Host>::init();
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_OMNISCOPE)
    omniscope::init(assemble_logger(this->table.value()));
    if (is_file_) {
      start_persist_thread();
    }
#endif
  }

  /// 从 OmniScope 控制通道取出调参 JSON，按键写回参数表并异步防抖落盘。
  void run() override
  {
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_OMNISCOPE)
    nlohmann::json data;
    while (omniscope::poll_json(data)) {
      if (!data.contains("param") || !data.contains("value")) continue;
      const std::string key = data.at("param").get<std::string>();
      const auto & raw_val = data.at("value");
      try {
        const auto val = json_to_param(this->table.value().get(key), raw_val);
        this->set(key, val);
        if (is_file_) {
          enqueue_persist(key, json_to_yaml_scalar(raw_val));
        }
      } catch (const std::exception & e) {
        omniscope::log("ERROR", "[Parameters] Reject hot-tune '{}': {}", key, e.what());
      }
    }
#endif
  }

private:
  static std::string resolve(const std::string & source)
  {
    if (source.find('\n') != std::string::npos) {
      return source;
    }
    return tools::project_path(source);
  }

  void enqueue_persist(const std::string & key, const std::string & yaml_val)
  {
    {
      std::lock_guard<std::mutex> lock(persist_mu_);
      dirty_keys_[key] = yaml_val;
      last_dirty_ = std::chrono::steady_clock::now();
    }
    persist_cv_.notify_one();
  }

  void flush_locked(std::unique_lock<std::mutex> & lock)
  {
    if (dirty_keys_.empty()) return;
    std::vector<std::pair<std::string, std::string>> updates;
    updates.reserve(dirty_keys_.size());
    for (const auto & kv : dirty_keys_) {
      updates.emplace_back(kv.first, kv.second);
    }
    dirty_keys_.clear();
    lock.unlock();

    const auto res = param_store::patch_keys_safely(
      resolved_path_, tools::default_template_path(), updates,
      tools::default_robot_backup_dir(), 20);
#ifdef AUTO_AIM_WITH_OMNISCOPE
    if (!res.ok) {
      omniscope::log("ERROR", "[Parameters] Failed to persist hot-tune: {}", res.error);
    } else {
      omniscope::log(
        "INFO", "[Parameters] Persisted {} key(s) to {}", updates.size(), resolved_path_);
    }
#else
    (void)res;
#endif
    lock.lock();
  }

  void start_persist_thread()
  {
    if (persist_running_) return;
    persist_running_ = true;
    persist_stop_ = false;
    persist_thread_ = std::thread([this] {
      std::unique_lock<std::mutex> lock(persist_mu_);
      while (true) {
        if (persist_stop_) {
          flush_locked(lock);
          break;
        }
        if (dirty_keys_.empty()) {
          persist_cv_.wait(lock, [this] { return persist_stop_ || !dirty_keys_.empty(); });
          continue;
        }
        const auto deadline = last_dirty_ + std::chrono::milliseconds(500);
        if (persist_cv_.wait_until(lock, deadline, [this] { return persist_stop_; })) {
          flush_locked(lock);
          break;
        }
        if (std::chrono::steady_clock::now() >= last_dirty_ + std::chrono::milliseconds(500)) {
          flush_locked(lock);
        }
      }
    });
  }

  void stop_persist_thread()
  {
    if (!persist_running_) return;
    {
      std::lock_guard<std::mutex> lock(persist_mu_);
      persist_stop_ = true;
    }
    persist_cv_.notify_all();
    if (persist_thread_.joinable()) {
      persist_thread_.join();
    }
    persist_running_ = false;
  }

  bool is_file_ = false;
  bool strict_validate_ = false;
  std::string resolved_path_;

  std::mutex persist_mu_;
  std::condition_variable persist_cv_;
  std::map<std::string, std::string> dirty_keys_;
  std::chrono::steady_clock::time_point last_dirty_{};
  std::thread persist_thread_;
  bool persist_running_ = false;
  bool persist_stop_ = false;
};

}  // namespace modules

#endif  // MODULES_PARAMS_PARAMETERS_HPP
