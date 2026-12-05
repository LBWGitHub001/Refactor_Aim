#ifndef MODULES_CBOARD_DEVICE_HPP
#define MODULES_CBOARD_DEVICE_HPP

#ifdef AUTO_AIM_WITH_IO
#include "modules/devices/cboard_device.hpp"
namespace modules
{
template <typename App>
using CBoardDevice = devices::CBoardDevice<App>;
}
#else
#include "modules/stub/cboard_device.hpp"
namespace modules
{
template <typename App>
using CBoardDevice = stub::CBoardDevice<App>;
}
#endif

#endif  // MODULES_CBOARD_DEVICE_HPP
