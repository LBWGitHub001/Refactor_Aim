#pragma once

#include <memory>

#ifdef AUTO_AIM_WITH_IO
#include "Driver/ros2/omni_nav_bridge.hpp"
#endif
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

struct OmniNavModule;

/// 哨兵全向相机与导航 ROS2 转接过程：独立旁路轮询发布，不阻塞主自瞄/打符热路径。
struct OmniBridgeProcess : tact::Process<OmniNavModule>
{
  using Base = tact::Process<OmniNavModule>;

  tact::ParamReader params;
  tact::GlobalRead<TrackVizFrame, "TrackViz"> track_viz;
#ifdef AUTO_AIM_WITH_IO
  std::unique_ptr<io::OmniNavBridge> bridge;
#endif

  /// @param parent 父全向导航模块
  explicit OmniBridgeProcess(OmniNavModule & parent);
  ~OmniBridgeProcess() override;

  void init() override;

  void apply()
  {
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_IO)
    if (bridge && bridge->is_running()) {
      (void)bridge->poll_and_publish_cameras();
    }
#endif
  }
};

}  // namespace modules
