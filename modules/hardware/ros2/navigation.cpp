#include "../navigation.hpp"
#include "ros2.hpp"

namespace io
{
struct RosNavigation final : Navigation
{
  ROS2 bridge;
  std::vector<int8_t> subscribe_enemy_status() override { return bridge.subscribe_enemy_status(); }
  void publish(const Eigen::Vector4d & target) override { bridge.publish(target); }
};

std::unique_ptr<Navigation> make_navigation() { return std::make_unique<RosNavigation>(); }
}  // namespace io
