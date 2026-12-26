#ifndef MODULES_MEMORY_GIMBAL_STATE_MEMORY_HPP
#define MODULES_MEMORY_GIMBAL_STATE_MEMORY_HPP

#include <mutex>

#include "modules/memory/blend.hpp"
#include "modules/uart/topics.hpp"
#include "tact/memory/global_memory.hpp"

// 让 TacT 应用级 GSM 的 `GlobalBus::at` 走带插值的时间表。
namespace tact
{
template <>
inline std::optional<DataHandle<io::GimbalState>>
GlobalMemory<io::GimbalState, modules::GimbalPose>::lookup(Timestamp t) const
{
  std::lock_guard<std::mutex> lock(this->mu_);
  return modules::memory_detail::blend_samples<Sample, io::GimbalState>(
    this->samples_, t, [](const io::GimbalState & a, const io::GimbalState & b, double k) {
      io::GimbalState out;
      out.mode = a.mode;
      out.yaw = static_cast<float>(
        static_cast<double>(a.yaw) +
        k * (static_cast<double>(b.yaw) - static_cast<double>(a.yaw)));
      out.pitch = static_cast<float>(
        static_cast<double>(a.pitch) +
        k * (static_cast<double>(b.pitch) - static_cast<double>(a.pitch)));
      out.yaw_vel = a.yaw_vel;
      out.pitch_vel = a.pitch_vel;
      out.bullet_speed = a.bullet_speed;
      out.bullet_count = a.bullet_count;
      out.q = a.q.slerp(k, b.q).normalized();
      return out;
    });
}
}  // namespace tact

namespace modules
{

/// 云台状态时间表。`at(t)` 对相邻两帧 slerp 四元数、线性插 yaw/pitch，不堵塞。
class GimbalStateMemory : public tact::GlobalMemory<io::GimbalState, GimbalPose>
{
public:
  /// @param capacity 条目数，默认 1000 对齐旧串口队列
  explicit GimbalStateMemory(std::size_t capacity = 1000)
  : tact::GlobalMemory<io::GimbalState, GimbalPose>(capacity)
  {
  }

  /// 不堵塞插值。不足两帧或落在表外时夹到最近样本。
  ///
  /// @param t 通常是图像时刻对应的纳秒戳
  /// @return 插值或夹取后的状态；表空则空
  std::optional<tact::DataHandle<io::GimbalState>> at(tact::Timestamp t) const
  {
    return this->lookup(t);
  }
};

}  // namespace modules

// 让 TacT 应用级 GSM 使用带插值的时间表，读写句柄仍按同一 Topic 解析。
namespace tact
{
template <>
struct global_memory_impl<io::GimbalState, modules::GimbalPose>
{
  using type = modules::GimbalStateMemory;
  static std::unique_ptr<type> make() { return std::make_unique<type>(); }
};
}  // namespace tact

#endif  // MODULES_MEMORY_GIMBAL_STATE_MEMORY_HPP
