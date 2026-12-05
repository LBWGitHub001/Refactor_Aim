#ifndef MODULES_BUS_UTIL_HPP
#define MODULES_BUS_UTIL_HPP

#include <chrono>
#include <cstdint>
#include <optional>

#include "tact/tact.hpp"

namespace modules
{

inline const tact::Timestamp kLatest{0};

inline tact::Timestamp to_ts(std::chrono::steady_clock::time_point t)
{
  return tact::Timestamp(
    std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());
}

template <typename T, typename Topic>
void put_latest(tact::GlobalBus<T, Topic> & bus, const T & value)
{
  bus.put(kLatest, value);
}

template <typename T, typename Topic>
void put_latest(tact::GlobalBus<T, Topic> * bus, const T & value)
{
  if (bus != nullptr) {
    put_latest(*bus, value);
  }
}

template <typename T, typename Topic>
std::optional<T> get_latest(const tact::GlobalBus<T, Topic> & bus)
{
  auto handle = bus.at(kLatest);
  if (!handle) {
    return std::nullopt;
  }
  return *handle->get();
}

template <typename T, typename Topic>
std::optional<T> get_latest(const tact::GlobalBus<T, Topic> * bus)
{
  if (bus == nullptr) {
    return std::nullopt;
  }
  return get_latest(*bus);
}

}  // namespace modules

#endif  // MODULES_BUS_UTIL_HPP
