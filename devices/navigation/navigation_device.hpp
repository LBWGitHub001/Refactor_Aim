#ifndef DEVICES_NAVIGATION_NAVIGATION_DEVICE_HPP
#define DEVICES_NAVIGATION_NAVIGATION_DEVICE_HPP

#include <memory>

#ifdef AUTO_AIM_WITH_IO
#include "Driver/navigation.hpp"
#endif
#include "modules/tact.hpp"

namespace modules
{

/// ROS 导航桥 Device。Process 仍按帧订阅敌情、发布目标，本组件只创建对象。
///
/// 无 Port。只在运行目标调用 `make_navigation()`。
template <typename App>
struct NavigationDevice : tact::Device<App>
{
  using Base = tact::Device<App>;

  /// @param parent 装配根
  explicit NavigationDevice(App & parent) : Base(parent) {}
  NavigationDevice(const NavigationDevice &) = delete;
  NavigationDevice & operator=(const NavigationDevice &) = delete;

  void init() override
  {
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_IO)
    nav_ = io::make_navigation();
#endif
  }

#ifdef AUTO_AIM_WITH_IO
  /// Process 按帧读写的导航桥。
  io::Navigation * navigation() { return nav_.get(); }
#endif

private:
#ifdef AUTO_AIM_WITH_IO
  std::unique_ptr<io::Navigation> nav_;
#endif
};

}  // namespace modules

#endif  // DEVICES_NAVIGATION_NAVIGATION_DEVICE_HPP
