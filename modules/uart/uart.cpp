#include "modules/uart/uart.h"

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
