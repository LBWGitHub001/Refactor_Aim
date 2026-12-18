#ifndef AUTO_AIM__KALMAN_MARKERS_HPP
#define AUTO_AIM__KALMAN_MARKERS_HPP

#include <vector>

#include <omniscope/marker.hpp>

#include "modules/tracker/track_state.hpp"

namespace tools::viz
{

/// TrackState EKF 的可视化。几何与原来一致，图元用 OmniScope Marker。
std::vector<omniscope::Marker> kalman_markers(const auto_aim::TrackState & target);

}  // namespace tools::viz

#endif
