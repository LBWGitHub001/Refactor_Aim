#include "modules/buff_detector/buff_detector.h"

namespace modules
{
template struct BuffDetector<"RawImage">;
template struct BuffDetector<"BuffImage">;
}  // namespace modules
