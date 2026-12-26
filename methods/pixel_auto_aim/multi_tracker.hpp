#ifndef METHODS_PIXEL_AUTO_AIM_MULTI_TRACKER_HPP
#define METHODS_PIXEL_AUTO_AIM_MULTI_TRACKER_HPP

#include <chrono>
#include <optional>
#include <unordered_map>
#include <vector>

#include "methods/armor.hpp"
#include "methods/pixel_auto_aim/camera_model.hpp"
#include "methods/pixel_auto_aim/robot_model.hpp"
#include "methods/pixel_auto_aim/types.hpp"
#include "methods/tracker/track_state.hpp"

namespace pixel_auto_aim
{

struct StepResult
{
  std::optional<auto_aim::TrackState> target;
  std::optional<auto_aim::ArmorName> selected_name;
  PixelTrackedDebug debug;
};

/// 多目标纯 2D 像素域 EKF 管理器。
class PixelMultiTracker
{
public:
  PixelMultiTracker() = default;
  explicit PixelMultiTracker(const PixelTrackerConfig & config) : config_(config) {}

  void set_config(const PixelTrackerConfig & config) { config_ = config; }
  const PixelTrackerConfig & config() const { return config_; }

  void reset();

  StepResult step(
    const std::vector<PixelArmor2d> & armors,
    const std::vector<PixelLightbar2d> & extra_lightbars,
    std::chrono::steady_clock::time_point timestamp, const PixelCameraModel & cam,
    bool lock_target_intent = false);

  const PixelRobotModel * model(auto_aim::ArmorName name) const;
  std::size_t active_count() const { return tracks_.size(); }

private:
  struct TrackEntry
  {
    PixelRobotModel model;
    std::chrono::steady_clock::time_point last_stamp{};
    std::chrono::steady_clock::time_point last_seen_stamp{};
    int missed_frames = 0;
  };

  PixelTrackerConfig config_{};
  std::unordered_map<auto_aim::ArmorName, TrackEntry> tracks_;
  std::optional<auto_aim::ArmorName> locked_name_;
};

}  // namespace pixel_auto_aim

#endif  // METHODS_PIXEL_AUTO_AIM_MULTI_TRACKER_HPP
