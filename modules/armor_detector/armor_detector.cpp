#include "modules/armor_detector/armor_detector.h"

namespace modules
{
void ArmorDetector::run()
{
  const ImageFrame * frame = this->template get<"RawImage">();
  if (frame == nullptr) {
    return;
  }
  auto raw = yolo.apply(frame->img);
  ArmorFrame out;
  out.image = *frame;
  out.armors = pnp.apply(post.apply(yolo.model.get(), std::move(raw), frame->id));
  this->template send<"ArmorObservations">(std::move(out));
}
}  // namespace modules
