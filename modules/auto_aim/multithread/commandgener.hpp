#ifndef AUTO_AIM_MULTITHREAD__HPP
#define AUTO_AIM_MULTITHREAD__HPP

#include <atomic>
#include <functional>
#include <condition_variable>
#include <thread>
#include <optional>

#include "Driver/command.hpp"
#include "modules/auto_aim/shooter.hpp"
#include "modules/auto_aim/tracker.hpp"
#include "modules/omniperception/decider.hpp"

namespace auto_aim
{
namespace multithread
{

class CommandGener
{
public:
  CommandGener(
    auto_aim::Shooter & shooter, auto_aim::Aimer & aimer,
    std::function<void(const io::Command &)> send, bool debug = false);

  ~CommandGener();

  /// 调试线程读取最近一次计算完成的快照。
  AimPoint aim_point()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return aim_point_;
  }

  void push(
    const std::list<auto_aim::TrackState> & targets, const std::chrono::steady_clock::time_point & t,
    double bullet_speed, const Eigen::Vector3d & gimbal_pos);

private:
  struct Input
  {
    std::list<auto_aim::TrackState> targets_;
    std::chrono::steady_clock::time_point t;
    // std::function<void()> decide;
    double bullet_speed;
    Eigen::Vector3d gimbal_pos;
  };

  std::function<void(const io::Command &)> send_;
  auto_aim::Shooter & shooter_;
  auto_aim::Aimer & aimer_;

  std::optional<Input> latest_;
  std::mutex mtx_;
  std::condition_variable cv_;
  std::thread thread_;
  AimPoint aim_point_{false, Eigen::Vector4d::Zero()};
  std::atomic<bool> stop_;
  bool debug_;

  void generate_command();
};

}  // namespace multithread

}  // namespace auto_aim

#endif  // AUTO_AIM_MULTITHREAD__HPP