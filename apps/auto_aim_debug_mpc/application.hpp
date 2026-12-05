#ifndef APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP
#define APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP

#include "apps/standard_mpc/application.hpp"

namespace auto_aim_debug_mpc_app
{

struct Application : standard_mpc_app::Application
{
  using standard_mpc_app::Application::Application;
};

}  // namespace auto_aim_debug_mpc_app

#endif  // APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP
