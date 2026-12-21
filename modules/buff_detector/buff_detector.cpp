#pragma once

// 由 buff_detector.h 包含。不要再包含该头文件：Clangd 把头文件当主 TU 时会重复定义。

namespace modules
{
void BuffDetector::run()
{
  const ImageFrame * frame = this->template get<"RawImage">();
  if (frame == nullptr) {
    return;
  }
  auto raw = yolo.apply(frame->img);
  this->template send<"BuffObservations">(post.apply(*frame, raw));
}
}  // namespace modules
