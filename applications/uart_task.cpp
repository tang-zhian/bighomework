#include "cmsis_os.h"
#include "io/dbus/dbus.hpp"
#include "referee/pm02/pm02.hpp"

// C板
sp::PM02 pm02(&huart6);
extern sp::DBus remote;

// 达妙
// sp::PM02 pm02(&huart1, false);

extern "C" void uart_task()
{
  pm02.request();
  //remote.request();

  while (true) {
    // 使用调试(f5)查看pm02内部变量的变化
    osDelay(10);
  }
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef * huart, uint16_t Size)
{
  auto stamp_ms = osKernelSysTick();
  if (huart == pm02.huart) {
    pm02.update(Size);
    pm02.request();
  }

  else if (huart == &huart3) {
    remote.update(Size, stamp_ms);
    remote.request();
  }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef * huart)
{
  if (huart == pm02.huart) {
    pm02.request();
  }
  else if (huart == &huart3) {
    remote.request();
  }
}