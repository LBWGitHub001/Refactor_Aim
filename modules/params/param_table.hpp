#ifndef MODULES_PARAMS_PARAM_TABLE_HPP
#define MODULES_PARAMS_PARAM_TABLE_HPP

#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace modules
{

/// 展平后的参数值。运行期不能改成另一种类型。
using ParamValue = std::variant<bool, int, double, std::string, std::vector<double>>;

/// 参数表总线的 Topic。整份 YAML 只占这一条 GlobalBus。
struct ParamTableTopic
{
};

/// 启动时由 YAML 建立的字符串键值表。运行期只能改已有键的值。
///
/// 嵌套 map 展成点号键，如 `ekf.q_xyz_acc_var`、`roi.x`。序列保持为一个键上的
/// `vector<double>`。角度仍按 YAML 原单位（度）存放，组装结构体时再换成弧度。
class ParamTable
{
public:
  /// 递归展平 YAML 根节点。根必须是 map。
  ///
  /// @param node 完整配置
  /// @return 键已冻结、代数为 0 的表
  /// @throws YAML::Exception 标量或序列无法落到允许的值类型
  static ParamTable from_yaml(const YAML::Node & node)
  {
    ParamTable table;
    flatten(node, "", table.values_);
    return table;
  }

  /// @param key 点号路径
  /// @return 表里是否有这个键
  bool contains(const std::string & key) const { return values_.find(key) != values_.end(); }

  /// 按名取值。`double` 接受整数键，`int` 只接受整数值。
  ///
  /// @tparam T `bool` / `int` / `double` / `std::string` / `std::vector<double>`
  /// @param key 点号路径
  /// @return 转换后的值
  /// @throws std::runtime_error 键不存在或类型不符
  template <typename T>
  T get(const std::string & key) const
  {
    const auto it = values_.find(key);
    if (it == values_.end()) {
      throw std::runtime_error("参数不存在: " + key);
    }
    if constexpr (std::is_same_v<T, double>) {
      if (const auto * d = std::get_if<double>(&it->second)) {
        return *d;
      }
      if (const auto * i = std::get_if<int>(&it->second)) {
        return static_cast<double>(*i);
      }
    } else if constexpr (std::is_same_v<T, int>) {
      if (const auto * i = std::get_if<int>(&it->second)) {
        return *i;
      }
      if (const auto * d = std::get_if<double>(&it->second)) {
        const int n = static_cast<int>(*d);
        if (*d == static_cast<double>(n)) {
          return n;
        }
      }
    } else if (const auto * v = std::get_if<T>(&it->second)) {
      return *v;
    }
    throw std::runtime_error("参数类型不符: " + key);
  }

  /// 键不存在时用默认值，存在则按 `get<T>` 取值。
  ///
  /// YAML 里本来就可缺的键沿用转换函数里的缺省，不是把错误输入改成可运行。
  ///
  /// @param key 点号路径
  /// @param fallback 键缺失时的值
  /// @return 表中的值或 `fallback`
  template <typename T>
  T get_or(const std::string & key, T fallback) const
  {
    if (!contains(key)) {
      return fallback;
    }
    return get<T>(key);
  }

  /// 改已有键的值。类型必须与建表时相同。
  ///
  /// @param key 点号路径
  /// @param value 新值
  /// @throws std::runtime_error 键不存在或类型改变
  void set(const std::string & key, ParamValue value)
  {
    const auto it = values_.find(key);
    if (it == values_.end()) {
      throw std::runtime_error("不能新增参数: " + key);
    }
    if (it->second.index() != value.index()) {
      throw std::runtime_error("参数类型不变: " + key);
    }
    it->second = std::move(value);
    ++generation_;
  }

  /// @param key 点号路径
  /// @return 该键当前存储的变体
  /// @throws std::runtime_error 键不存在
  const ParamValue & at(const std::string & key) const
  {
    const auto it = values_.find(key);
    if (it == values_.end()) {
      throw std::runtime_error("参数不存在: " + key);
    }
    return it->second;
  }

  /// @return 成功 `set` 的次数。组装侧用它判断要不要写回算法对象。
  std::uint64_t generation() const { return generation_; }

  /// 代数变化时记下新值并返回 true，否则返回 false。
  ///
  /// @param seen 调用方上次处理过的代数，传入 `max` 时第一次必为 true
  /// @return 表比 `seen` 新
  bool advanced(std::uint64_t & seen) const
  {
    if (generation_ == seen) {
      return false;
    }
    seen = generation_;
    return true;
  }

private:
  std::map<std::string, ParamValue> values_;
  std::uint64_t generation_ = 0;

  static bool is_bool_scalar(const std::string & text)
  {
    return text == "true" || text == "True" || text == "TRUE" || text == "yes" || text == "Yes" ||
           text == "YES" || text == "false" || text == "False" || text == "FALSE" || text == "no" ||
           text == "No" || text == "NO";
  }

  static ParamValue parse_scalar(const YAML::Node & node)
  {
    const std::string text = node.Scalar();
    if (is_bool_scalar(text)) {
      return node.as<bool>();
    }
    // 带小数点或指数的先当 double，失败再当字符串，避免把模型路径当成数字。
    if (text.find_first_of(".eE") != std::string::npos) {
      try {
        return node.as<double>();
      } catch (const YAML::Exception &) {
        return text;
      }
    }
    try {
      return node.as<int>();
    } catch (const YAML::Exception &) {
      try {
        return node.as<double>();
      } catch (const YAML::Exception &) {
        return text;
      }
    }
  }

  static void flatten(
    const YAML::Node & node, const std::string & prefix, std::map<std::string, ParamValue> & out)
  {
    if (node.IsMap()) {
      for (auto it = node.begin(); it != node.end(); ++it) {
        const std::string key = it->first.as<std::string>();
        const std::string path = prefix.empty() ? key : prefix + "." + key;
        flatten(it->second, path, out);
      }
      return;
    }
    if (node.IsSequence()) {
      std::vector<double> values;
      values.reserve(node.size());
      for (const auto & item : node) {
        values.push_back(item.as<double>());
      }
      out[prefix] = std::move(values);
      return;
    }
    if (node.IsScalar()) {
      out[prefix] = parse_scalar(node);
    }
  }
};

}  // namespace modules

#endif  // MODULES_PARAMS_PARAM_TABLE_HPP
