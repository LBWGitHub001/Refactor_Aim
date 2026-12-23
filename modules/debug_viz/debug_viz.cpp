#pragma once

#include "debug_viz.h"

namespace modules
{

template <typename App>
void DebugVizModule<App>::run()
{
  render.apply();
}

}  // namespace modules
