#ifndef DRIVER_SERIAL_BUS_UART_PARAMS_HPP
#define DRIVER_SERIAL_BUS_UART_PARAMS_HPP

#include <string>

namespace io
{

/// 串口设备路径和波特率。
struct UartParams
{
  std::string com_port;
  int baud_rate = 115200;
};

}  // namespace io

#endif  // DRIVER_SERIAL_BUS_UART_PARAMS_HPP
