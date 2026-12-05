#ifndef MODULES_TOPICS_HPP
#define MODULES_TOPICS_HPP

#include <chrono>
#include <cstdint>
#include <list>
#include <optional>

#include <Eigen/Dense>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"
#include "types/command.hpp"
#include "types/gimbal_pose.hpp"
#include "types/image_frame.hpp"
#include "types/mode.hpp"

namespace modules
{

// --- Port Topic（1-1）---------------------------------------------------------

struct CamToDet {};
struct CamToSwitch {};
struct SwitchToRoute {};
struct RouteCtrl {};
struct SwitchToAim {};
struct SwitchToBuff {};
struct DetToTrack {};
struct TrackToAim {};
struct BuffDetToTrack {};
struct AimToUart {};
struct BuffToUart {};
struct CmdToUart {};
struct CmdSelCtrl {};
struct Usb0ToDet {};
struct Usb1ToDet {};

// --- GlobalBus Topic ----------------------------------------------------------

struct PoseByTime {};
struct ModeLatest {};
struct ChassisByTime {};
struct Omni0Latest {};
struct Omni1Latest {};

// --- 载荷 ---------------------------------------------------------------------

enum class Route : int { None = 0, Aim, Buff };

struct ArmorFrame
{
  int id = -1;
  std::chrono::steady_clock::time_point timestamp{};
  std::list<auto_aim::Armor> armors;
  bool valid = false;
  double yaw = 0;
  double pitch = 0;
  double distance = 3.0;
};

struct TargetFrame
{
  int id = -1;
  std::chrono::steady_clock::time_point timestamp{};
  std::list<auto_aim::Target> targets;
  Eigen::Vector3d gimbal_pos{0, 0, 0};
  double bullet_speed = 0;
  bool valid = false;
  double yaw = 0;
  double pitch = 0;
  double distance = 0;
};

struct BuffObs
{
  int id = -1;
  std::chrono::steady_clock::time_point timestamp{};
  bool visible = false;
  bool big = false;
  double yaw = 0;
  double pitch = 0;
};

struct CommandPacket
{
  types::Command cmd;
  int frame_id = -1;
  std::uint64_t seq = 0;
};

struct OmniArmorList
{
  std::list<auto_aim::Armor> armors;
  double delta_yaw = 0;
  double delta_pitch = 0;
  bool valid = false;
  int source = -1;
};

inline Route route_for(types::Mode mode)
{
  switch (mode) {
    case types::auto_aim:
    case types::outpost:
      return Route::Aim;
    case types::small_buff:
    case types::big_buff:
      return Route::Buff;
    case types::idle:
      return Route::None;
  }
  return Route::None;
}

inline std::uint64_t mask_for(Route route)
{
  switch (route) {
    case Route::Aim:
      return std::uint64_t{1} << 0;
    case Route::Buff:
      return std::uint64_t{1} << 1;
    case Route::None:
      return 0;
  }
  return 0;
}

inline std::size_t cmd_index_for(Route route)
{
  return route == Route::Buff ? std::size_t{1} : std::size_t{0};
}

}  // namespace modules

#endif  // MODULES_TOPICS_HPP
