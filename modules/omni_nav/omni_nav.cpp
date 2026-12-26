#include "modules/omni_nav/omni_nav.h"

namespace modules
{
OmniBridgeProcess::OmniBridgeProcess(OmniNavModule & parent) : Base(parent) {}

OmniBridgeProcess::~OmniBridgeProcess()
{
#ifdef AUTO_AIM_WITH_IO
  if (bridge) {
    bridge->stop();
  }
#endif
}

void OmniBridgeProcess::init()
{
  this->initParam(params);
  this->InitBus(track_viz);
}

void OmniNavModule::init()
{
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_IO)
  auto & cams = this->getComponent<MultiUsbCameraDevice>();
  bridge.bridge = io::make_omni_nav_bridge();
  if (bridge.bridge) {
    bridge.bridge->attach_cameras(cams.cameras());
    (void)bridge.bridge->start();
  }
#endif
}

void OmniNavModule::run()
{
  bridge.apply();
}
}  // namespace modules
