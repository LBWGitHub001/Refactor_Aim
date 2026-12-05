#ifndef APPS_STANDARD_MPC_APPLICATION_HPP
#define APPS_STANDARD_MPC_APPLICATION_HPP

#include "apps/standard/application.hpp"

namespace standard_mpc_app
{

struct Application : standard_app::Application
{
  explicit Application(std::string path = {}) : standard_app::Application(std::move(path))
  {
    aim.use_planner = true;
  }
};

}  // namespace standard_mpc_app

#endif  // APPS_STANDARD_MPC_APPLICATION_HPP
