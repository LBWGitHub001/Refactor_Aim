#ifndef MODULES_HARDWARE_NAVIGATION_HPP
#define MODULES_HARDWARE_NAVIGATION_HPP

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <vector>

namespace io
{
struct Navigation
{
  virtual ~Navigation() = default;
  virtual std::vector<int8_t> subscribe_enemy_status() = 0;
  virtual void publish(const Eigen::Vector4d & target) = 0;
};

std::unique_ptr<Navigation> make_navigation();

}  // namespace io

#endif  // MODULES_HARDWARE_NAVIGATION_HPP
