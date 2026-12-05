#ifndef MODULES_MEMORY_CHASSIS_STATE_MEMORY_HPP
#define MODULES_MEMORY_CHASSIS_STATE_MEMORY_HPP

#include <mutex>

#include "blend.hpp"
#include "modules/topics.hpp"
#include "tact/memory/global_memory.hpp"

namespace modules
{

/// 底盘加速度时间表。`at(t)` 对 acc_x/y/z 线性插值，不堵塞。
class ChassisStateMemory : public tact::GlobalMemory<io::ChassisState, ChassisStateTopic>
{
 public:
  /// @param capacity 条目数，默认 1000 对齐旧串口队列
  explicit ChassisStateMemory(std::size_t capacity = 1000)
  : tact::GlobalMemory<io::ChassisState, ChassisStateTopic>(capacity)
  {}

  /// 不堵塞插值。不足两帧或落在表外时夹到最近样本。
  ///
  /// @param t 通常是图像时刻对应的纳秒戳
  /// @return 插值或夹取后的加速度；表空则空
  std::optional<tact::DataHandle<io::ChassisState>> lookup(tact::Timestamp t) const override
  {
    std::lock_guard<std::mutex> lock(this->mu_);
    return memory_detail::blend_samples<Sample, io::ChassisState>(
      this->samples_, t, [](const io::ChassisState & a, const io::ChassisState & b, double k) {
        io::ChassisState out;
        out.acc_x = static_cast<float>(
          static_cast<double>(a.acc_x) +
          k * (static_cast<double>(b.acc_x) - static_cast<double>(a.acc_x)));
        out.acc_y = static_cast<float>(
          static_cast<double>(a.acc_y) +
          k * (static_cast<double>(b.acc_y) - static_cast<double>(a.acc_y)));
        out.acc_z = static_cast<float>(
          static_cast<double>(a.acc_z) +
          k * (static_cast<double>(b.acc_z) - static_cast<double>(a.acc_z)));
        return out;
      });
  }
};

}  // namespace modules

#endif  // MODULES_MEMORY_CHASSIS_STATE_MEMORY_HPP
