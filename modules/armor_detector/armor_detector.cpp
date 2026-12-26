#include "modules/armor_detector/armor_detector.h"

namespace modules
{
template struct ArmorDetector<"RawImage">;
template struct ArmorDetector<"ArmorImage">;
}  // namespace modules
