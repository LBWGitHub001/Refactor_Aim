#include "application.hpp"
#include "apps/run_application.hpp"

int main(int argc, char ** argv)
{
  return apps::run_application<mt_auto_aim_debug::Application>(
    argc, argv, "configs/sentry_src.yaml");
}
