#include "cmsis_os.h"
#include "io/buzzer/buzzer.hpp"
#include "io/can/can.hpp"
#include "io/dbus/dbus.hpp"
#include "motor/rm_motor/rm_motor.hpp"

// C板
sp::Buzzer buzzer(&htim4, TIM_CHANNEL_3, 84e6);

// 达妙

extern sp::RM_Motor motor_3508_1;
extern sp::RM_Motor motor_3508_2;
extern sp::RM_Motor motor_3508_3;
extern sp::RM_Motor motor_3508_4;

extern sp::CAN can2;

extern "C" void buzzer_task()
{
  osDelay(200);
  while (true) {
    auto stamp_ms = osKernelSysTick();
    if (motor_3508_1.is_alive(stamp_ms) == 0) {
      buzzer.set(5000, 0.1);

      for (int i = 0; i < 6; i++) {
        buzzer.start();
        osDelay(100);
        buzzer.stop();
        osDelay(100);
      }
    }

    else if (motor_3508_2.is_alive(stamp_ms) == 0) {
      buzzer.set(3000, 0.1);

      for (int i = 0; i < 6; i++) {
        buzzer.start();
        osDelay(100);
        buzzer.stop();
        osDelay(100);
      }
    }

    osDelay(100);
  }
}
