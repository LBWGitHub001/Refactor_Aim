#pragma once

// 由 uart.h 包含。不要再包含该头文件：Clangd 把头文件当主 TU 时会重复定义。

namespace modules
{
void UartTxModule::run()
{
  const io::GimbalCommand * cmd = this->template get<"AimCommand">();
  if (cmd == nullptr) {
    return;
  }
  send.apply(*cmd);
}
}  // namespace modules
