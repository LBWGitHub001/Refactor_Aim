#ifndef MODULES_MEMORY_IMAGE_FRAME_MEMORY_HPP
#define MODULES_MEMORY_IMAGE_FRAME_MEMORY_HPP

#include <cstddef>
#include <memory>

#include "modules/camera/frame.hpp"
#include "tact/memory/global_memory.hpp"

namespace modules
{

/// 图像帧环形共享内存（GSM）。
/// 容量默认 32 帧，消费者按 `to_ts(ref.timestamp)` 查询并校验 `id == ref.frame_id`。
class ImageFrameMemory : public tact::GlobalMemory<ImageFrame, ImageFrameTopic>
{
public:
  explicit ImageFrameMemory(std::size_t capacity = 32)
  : tact::GlobalMemory<ImageFrame, ImageFrameTopic>(capacity)
  {
  }
};

}  // namespace modules

namespace tact
{
template <>
struct global_memory_impl<modules::ImageFrame, modules::ImageFrameTopic>
{
  using type = modules::ImageFrameMemory;
  static std::unique_ptr<type> make() { return std::make_unique<type>(); }
};
}  // namespace tact

#endif  // MODULES_MEMORY_IMAGE_FRAME_MEMORY_HPP
