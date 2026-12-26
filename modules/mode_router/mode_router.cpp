#include "modules/mode_router/mode_router.h"

namespace modules
{
RouteProcess::RouteProcess(ModeRouterModule & parent) : Base(parent) {}

void RouteProcess::init()
{
  this->InitBus(gimbal);
}

void ModeRouterModule::run()
{
  auto h = this->template handle<"RawImage">();
  if (!h) {
    return;
  }
  if (route.is_buff_mode()) {
    this->template send<"BuffImage">(h);
  } else {
    this->template send<"ArmorImage">(h);
  }
}
}  // namespace modules
