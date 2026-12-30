#include "modules/pixel_detector/pixel_detector.h"

namespace modules
{

void PixelArmorDetector::run()
{
  const ImageFrame * frame = this->template get<"RawImage">();
  if (frame == nullptr) {
    return;
  }
  auto raw = yolo.apply(frame->img);
  auto armors = post.apply(yolo.model.get(), std::move(raw), frame->id);
  PixelArmorFrame out = frontend.apply(*frame, std::move(armors));
  out.detect_fps = update_detect_fps();
  this->template send<"PixelArmorObservations">(std::move(out));
}

}  // namespace modules
