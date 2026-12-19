#pragma once

#include <list>
#include <optional>
#include <vector>

#include "methods/armor.hpp"

namespace auto_aim
{
/// 上次跟踪的身份。空身份表示重新捕获，选板无需读取滤波器。
struct ArmorIdentity
{
  ArmorName name;
  ArmorType type;
  bool matches(const Armor & armor) const { return armor.name == name && armor.type == type; }
};

/// 无状态选板规则。只接收候选板、身份或预测几何，不持有 Tracker。
class Target
{
public:
  /// 按可选的敌方颜色过滤，再按优先级和离画面中心的距离稳定排序。
  static void rank(std::list<Armor> & armors, std::optional<Color> enemy = std::nullopt);

  /// 重新捕获时只选第一块；连续跟踪时保留同一身份的全部观测。
  static std::list<Armor> select(
    const std::list<Armor> & ranked, std::optional<ArmorIdentity> identity);

  /// 只保留锁定的兵种。未建立过跟踪时不使用未初始化的锁定值。
  static void lock(std::list<Armor> & armors, std::optional<ArmorName> name);

  /// 在最近的至多三块预测板中选角度误差最小者，无有效候选时返回空。
  static std::optional<int> associate(
    const Armor & observation, const std::vector<Eigen::Vector4d> & predictions);
};
}  // namespace auto_aim
