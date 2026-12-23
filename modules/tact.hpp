#ifndef MODULES_TACT_HPP
#define MODULES_TACT_HPP

/// 本线用到的 TacT 头。不带 Server / DataFanout / DataSelector。
#include "tact/tact.hpp"

namespace modules
{

/// 所有组件共用的 TacT 2.0 宿主。派生 Application 不再作为父类型。
using Host = tact::Application<>;

}  // namespace modules

#endif  // MODULES_TACT_HPP
