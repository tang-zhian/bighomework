//#include "applications/control_task.cpp"
// #include "cmsis_os.h"
// #include "io/dbus/dbus.hpp"
#include "io/plotter/plotter.hpp"
// #include "motor/rm_motor/rm_motor.hpp"
// #include "motor/super_cap/super_cap.hpp"

#include "cmsis_os.h"
#include "io/can/can.hpp"
#include "io/dbus/dbus.hpp"
#include "motor/rm_motor/rm_motor.hpp"
#include "motor/super_cap/super_cap.hpp"
#include "referee/pm02/pm02.hpp"
#include "tools/math_tools/math_tools.hpp"
#include "tools/mecanum/mecanum.hpp"
#include "tools/pid/pid.hpp"

extern sp::DBus remote;
extern sp::RM_Motor motor_3508_1;
extern sp::RM_Motor motor_3508_2;
extern sp::RM_Motor motor_3508_3;
extern sp::RM_Motor motor_3508_4;
sp::Plotter plotter(&huart1);
extern sp::SuperCap super_cap;
extern float Pa;
extern float P;
extern sp::PM02 pm02;

// float dt = 0.01f;
// float kp = 0.4f, ki = 0.0f, kd = 0.0f;
// float max_out = 1.0f, max_iout = 0.5f;
// float alpha = 0.5f;
// bool angular = true;
// bool dynamic = false;

extern sp::PID motor_3508_10;
extern sp::PID motor_3508_20;
extern sp::PID motor_3508_30;
extern sp::PID motor_3508_40;
extern float vy;
extern sp::Mecanum car;  //(0.077, 0.185, 0.165, false, false, false, false);

//Pa = super_cap.power_out - super_cap.power_in;

extern "C" void plotter_task()
{
  while (true) {
    // plotter.plot(car.speed_rr,car.speed_lr,car.speed_rf,car.speed_lf);
    // plotter.plot(car.speed_rf, motor_3508_1.speed);
    //plotter.plot(remote.ch_lh, motor_3508_3.speed);
    //plotter.plot(remote.ch_lh, motor_3508_4.speed);
    // plotter.plot(remote.ch_lh, motor_3508_10.out);
    // plotter.plot(remote.ch_lh, motor_3508_20.out);
    // plotter.plot(remote.ch_lh, motor_3508_30.out);
    //plotter.plot(remote.ch_lh, motor_3508_40.out);

   // plotter.plot(Pa, P, super_cap.power_in, pm02.power_heat.buffer_energy, super_cap.power_out);
    plotter.plot(Pa,P);
    osDelay(10);  // 100Hz
  }
}