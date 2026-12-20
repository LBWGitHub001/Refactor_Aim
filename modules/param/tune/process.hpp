#pragma once

#include "modules/params/param_table.hpp"
#include "modules/tact.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>
#endif

#include <cstdint>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>

namespace modules
{

template <typename Parent>
struct TuneProcess;

#ifdef AUTO_AIM_WITH_OMNISCOPE
/// 把 Host 下发的 JSON 值收成表里已有键的存储类型。
///
/// @param stored 当前键的变体，决定目标类型
/// @param value `{"param","value"}` 里的 `value`
/// @return 与 `stored` 同类型的新值
/// @throws nlohmann::json::exception 或 std::runtime_error 值无法落到存储类型
inline ParamValue json_to_param(const ParamValue & stored, const nlohmann::json & value)
{
  return std::visit(
    [&](const auto & current) -> ParamValue {
      using Stored = std::decay_t<decltype(current)>;
      if constexpr (std::is_same_v<Stored, bool>) {
        return value.get<bool>();
      } else if constexpr (std::is_same_v<Stored, int>) {
        if (value.is_number_integer()) {
          return value.get<int>();
        }
        const double d = value.get<double>();
        const int n = static_cast<int>(d);
        if (d != static_cast<double>(n)) {
          throw std::runtime_error("整数参数收到小数");
        }
        return n;
      } else if constexpr (std::is_same_v<Stored, double>) {
        return value.get<double>();
      } else if constexpr (std::is_same_v<Stored, std::string>) {
        return value.get<std::string>();
      } else {
        return value.get<std::vector<double>>();
      }
    },
    stored);
}
#endif

/// 一拍把 OmniScope 队列里的改值写进 `ParamTable`。没有 OmniScope 时为空操作。
template <typename Parent>
struct TuneProcess : tact::Process<Parent>
{
  using Base = tact::Process<Parent>;
#ifdef AUTO_AIM_WITH_OMNISCOPE
  std::int64_t seq = 0;
#endif

  /// @param parent 父参数 Module
  explicit TuneProcess(Parent & parent) : Base(parent) {}

  /// 消费 `{"param":"...","value":...}`。键必须已经在表里。
  void apply()
  {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    auto * table = this->parent().table;
    nlohmann::json data;
    while (omniscope::poll_json(data)) {
      if (!data.contains("param") || !data.contains("value")) {
        continue;
      }
      const std::string key = data.at("param").template get<std::string>();
      ParamTable next = table->value();
      next.set(key, json_to_param(next.at(key), data.at("value")));
      table->put(tact::Timestamp{++seq}, std::move(next));
    }
#endif
  }
};

}  // namespace modules
