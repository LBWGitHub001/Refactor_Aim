#ifndef MODULES_TRACKER_SELECT_PROCESS_HPP
#define MODULES_TRACKER_SELECT_PROCESS_HPP

#include <list>

#include <opencv2/core.hpp>

#include "modules/armor.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

template <typename App>
struct TrackerModule;

/// 给选板用的跟踪提示。lost 时只按距离和优先级取一块；否则按 name/type 关联。
struct SelectHint
{
  bool lost = true;
  auto_aim::ArmorName name = auto_aim::ArmorName::not_armor;
  auto_aim::ArmorType type = auto_aim::ArmorType::small;
};

/// 只选板。滤色、排序、按 hint 关联；不解 PnP，不碰 EKF。
template <typename App>
struct SelectProcess : tact::Process<TrackerModule<App>>
{
  using Base = tact::Process<TrackerModule<App>>;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::TrackParams, TrackParamsTopic>;

  ParamsBus::ReadOnly params_;

  /// @param parent 父跟踪 Module
  explicit SelectProcess(TrackerModule<App> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
    enemy_color_ = params_.value().enemy_color;
  }

  /// 滤掉非敌方颜色，先按到画面中心距离再按 priority 排序，再按 hint 留下要解的板。
  ///
  /// @param armors 检测给出的 2D 板，尚未 solve
  /// @param hint Kalman 当前是否 lost，以及正在跟的 name/type
  /// @return 未解算的 2D 板；lost 时最多一块（front），跟踪时同 name 且同 type 的全部
  std::list<auto_aim::Armor> apply(
    const std::list<auto_aim::Armor> & armors, const SelectHint & hint)
  {
    std::list<auto_aim::Armor> selected = armors;
    selected.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });

    // 与原 Tracker::track 相同：先近后远，再按 priority；list::sort 稳定，同优先级保留距离序。
    selected.sort([](const auto_aim::Armor & a, const auto_aim::Armor & b) {
      cv::Point2f img_center(1440 / 2, 1080 / 2);
      const auto distance_1 = cv::norm(a.center - img_center);
      const auto distance_2 = cv::norm(b.center - img_center);
      return distance_1 < distance_2;
    });
    selected.sort([](const auto_aim::Armor & a, const auto_aim::Armor & b) {
      return a.priority < b.priority;
    });

    if (hint.lost) {
      if (selected.empty()) {
        return {};
      }
      return {selected.front()};
    }

    selected.remove_if([&](const auto_aim::Armor & a) {
      return a.name != hint.name || a.type != hint.type;
    });
    return selected;
  }

 private:
  auto_aim::Color enemy_color_ = auto_aim::Color::blue;
};

}  // namespace modules

#endif  // MODULES_TRACKER_SELECT_PROCESS_HPP
