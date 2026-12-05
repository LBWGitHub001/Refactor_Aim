#ifndef APPS_UAV_APPLICATION_HPP
#define APPS_UAV_APPLICATION_HPP

#include "apps/standard/application.hpp"

namespace uav_app
{

struct Application : standard_app::Application
{
  using standard_app::Application::Application;
};

}  // namespace uav_app

#endif  // APPS_UAV_APPLICATION_HPP
