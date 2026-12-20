#ifndef MODULES_PARAMS_PARAM_TABLE_HPP
#define MODULES_PARAMS_PARAM_TABLE_HPP

#include <string>
#include <type_traits>
#include <variant>
#include <vector>

#include "tact/component/param_table.hpp"

namespace modules
{

using tact::ParameterValue;
using tact::ParamTable;
using tact::ParamTopic;

/// 按约定类型取出表中已有键。`double` 接受整数键。
///
/// @tparam T `bool` / `int` / `double` / `std::string` / `std::vector<double>`
/// @param table 已展平的参数表
/// @param key 点号路径
/// @return 转换后的值
/// @throws std::bad_variant_access 或 std::runtime_error 键不存在或类型不符
template <typename T>
T param(const ParamTable & table, const std::string & key)
{
  const auto & value = table.get(key);
  if constexpr (std::is_same_v<T, double>) {
    if (const auto * d = std::get_if<double>(&value)) {
      return *d;
    }
    return static_cast<double>(std::get<int>(value));
  } else if constexpr (std::is_same_v<T, int>) {
    if (const auto * i = std::get_if<int>(&value)) {
      return *i;
    }
    const double d = std::get<double>(value);
    return static_cast<int>(d);
  } else {
    return std::get<T>(value);
  }
}

/// 键不存在时用默认值。YAML 里本来就可缺的键沿用转换函数里的缺省。
///
/// @param table 已展平的参数表
/// @param key 点号路径
/// @param fallback 键缺失时的值
/// @return 表中的值或 `fallback`
template <typename T>
T param_or(const ParamTable & table, const std::string & key, T fallback)
{
  if (!table.contains(key)) {
    return fallback;
  }
  return param<T>(table, key);
}

}  // namespace modules

#endif  // MODULES_PARAMS_PARAM_TABLE_HPP
