#include "application.hpp"
#include "apps/run_application.hpp"

int main(int argc, char ** argv)
{
  return apps::run_application<waggle::Application>(argc, argv, "configs/sentry_src.yaml");
}
