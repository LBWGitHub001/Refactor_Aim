#ifndef MODULES_PARAMS_PARAMETERS_HPP
#define MODULES_PARAMS_PARAMETERS_HPP

#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "modules/params/assemble.hpp"
#endif
#include "modules/params/param_table.hpp"
#include "modules/tact.hpp"
#include "tact/component/parameter.hpp"
#include "tact/trigger/timer.hpp"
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
#endif

/// 启动时读一次 YAML，展平后写入 `ParamTopic`。
///
/// 文件路径相对工程根解析。运行期不重载文件；链接 OmniScope 时每拍消费
/// `{"param","value"}` 并 `set` 已有键。
struct Parameters : tact::Parameter<Host>
{
  /// @param app 装配根，声明顺序必须在消费者之前
  /// @param source 配置文件路径，或带换行的 YAML 文本
  explicit Parameters(Host & app, std::string source)
  : tact::Parameter<Host>(app, resolve(std::move(source)))
  {
  }

  void init() override
  {
    tact::Parameter<Host>::init();
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_OMNISCOPE)
    omniscope::init(assemble_logger(this->table->value()));
#endif
  }

  /// 从 OmniScope 控制通道取出调参 JSON，按键写回参数表。
  void run() override
  {
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_OMNISCOPE)
    nlohmann::json data;
    while (omniscope::poll_json(data)) {
      if (!data.contains("param") || !data.contains("value")) continue;
      const std::string key = data.at("param").get<std::string>();
      this->set(key, json_to_param(this->table->value().get(key), data.at("value")));
    }
#endif
  }

private:
  static std::string resolve(std::string source)
  {
    if (source.find('\n') != std::string::npos) {
      return source;
    }
    return tools::project_path(source);
  }
};

}  // namespace modules

#endif  // MODULES_PARAMS_PARAMETERS_HPP
