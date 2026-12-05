#ifndef MODULES_MEMORY_BLEND_HPP
#define MODULES_MEMORY_BLEND_HPP

#include <cstddef>
#include <optional>
#include <vector>

#include "tact/core/data/data_handle.hpp"
#include "tact/core/data/timestamp.hpp"

namespace modules
{
namespace memory_detail
{

/// 在已按时间排好的样本上做不堵塞插值。
///
/// 空表返回空；只有一条或 t 落在两端之外则夹到最近样本；中间则 `blend(a,b,k)`。
///
/// @tparam Sample 含 `t` 与 `handle` 的条目
/// @tparam Type 载荷
/// @tparam Blend `Type(const Type &, const Type &, double k)`
/// @param samples 时间表，须单调不减
/// @param t 查询时刻
/// @param blend 两端样本与比例 k∈[0,1]
/// @return 夹取的原句柄，或新算的插值句柄
template <typename Sample, typename Type, typename Blend>
std::optional<tact::DataHandle<Type>> blend_samples(
  const std::vector<Sample> & samples, tact::Timestamp t, Blend && blend)
{
  if (samples.empty()) {
    return std::nullopt;
  }
  if (samples.size() == 1 || t <= samples.front().t) {
    return samples.front().handle;
  }
  if (t >= samples.back().t) {
    return samples.back().handle;
  }
  for (std::size_t i = 1; i < samples.size(); ++i) {
    if (t <= samples[i].t) {
      const Sample & a = samples[i - 1];
      const Sample & b = samples[i];
      const Type * pa = a.handle.get();
      const Type * pb = b.handle.get();
      if (pa == nullptr || pb == nullptr) {
        return std::nullopt;
      }
      const double den = static_cast<double>(b.t.ns() - a.t.ns());
      const double k =
        (den == 0.0) ? 0.0 : static_cast<double>(t.ns() - a.t.ns()) / den;
      return tact::DataHandle<Type>(blend(*pa, *pb, k));
    }
  }
  return samples.back().handle;
}

}  // namespace memory_detail
}  // namespace modules

#endif  // MODULES_MEMORY_BLEND_HPP
