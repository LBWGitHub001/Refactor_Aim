#pragma once

// 模板实现随模块声明一起实例化。
#include "uart.h"

namespace modules
{
template <typename App>
void UartTxModule<App>::run()
{
  const io::GimbalCommand * cmd = this->Port::template get<AimCommand>();
  if (cmd == nullptr) {
    return;
  }
  send.apply(*cmd);
}
}  // namespace modules
