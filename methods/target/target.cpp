#include "methods/target/target.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "tools/math_tools.hpp"

namespace auto_aim
{
void Target::rank(std::list<Armor> & armors, std::optional<Color> enemy)
{
  if (enemy) armors.remove_if([&](const Armor & a) { return a.color != *enemy; });
  const cv::Point2f center(720, 540);
  armors.sort([&](const Armor & a, const Armor & b) {
    if (a.priority != b.priority) return a.priority < b.priority;
    return cv::norm(a.center - center) < cv::norm(b.center - center);
  });
}

std::list<Armor> Target::select(
  const std::list<Armor> & ranked, std::optional<ArmorIdentity> identity)
{
  if (ranked.empty()) return {};
  if (!identity) return {ranked.front()};
  std::list<Armor> selected;
  for (const auto & armor : ranked) {
    if (identity->matches(armor)) selected.push_back(armor);
  }
  return selected;
}

void Target::lock(std::list<Armor> & armors, std::optional<ArmorName> name)
{
  if (name) armors.remove_if([&](const Armor & a) { return a.name != *name; });
}

std::optional<int> Target::associate(
  const Armor & observation, const std::vector<Eigen::Vector4d> & predictions)
{
  std::vector<int> ids;
  for (int i = 0; i < static_cast<int>(predictions.size()); ++i) {
    if (predictions[i].allFinite()) ids.push_back(i);
  }
  std::sort(ids.begin(), ids.end(), [&](int a, int b) {
    return predictions[a].head<3>().squaredNorm() < predictions[b].head<3>().squaredNorm();
  });
  double best = std::numeric_limits<double>::infinity();
  std::optional<int> result;
  for (size_t i = 0; i < std::min<size_t>(3, ids.size()); ++i) {
    const auto & xyza = predictions[ids[i]];
    const auto ypd = tools::xyz2ypd(xyza.head<3>());
    const double error = std::abs(tools::limit_rad(observation.ypr_in_world[0] - xyza[3])) +
                         std::abs(tools::limit_rad(observation.ypd_in_world[0] - ypd[0]));
    if (error < best) {
      result = ids[i];
      best = error;
    }
  }
  return result;
}
}  // namespace auto_aim
