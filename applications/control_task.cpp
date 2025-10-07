#include <math.h>
#include <stdio.h>

#include "cmsis_os.h"
#include "io/can/can.hpp"
#include "io/dbus/dbus.hpp"
#include "motor/rm_motor/rm_motor.hpp"
#include "motor/super_cap/super_cap.hpp"
#include "referee/pm02/pm02.hpp"
#include "referee/referee_protocol/referee_protocol.hpp"
#include "tools/math_tools/math_tools.hpp"
#include "tools/mecanum/mecanum.hpp"
#include "tools/pid/pid.hpp"

//实例化一个遥控器
sp::DBus remote(&huart3);

//实例化can2
sp::CAN can2(&hcan2);
//*试着初始化4个电机
sp::RM_Motor motor_3508_1(1, sp::RM_Motors::M3508, 14.9f);
sp::RM_Motor motor_3508_2(2, sp::RM_Motors::M3508, 14.9f);
sp::RM_Motor motor_3508_3(3, sp::RM_Motors::M3508, 14.9f);
sp::RM_Motor motor_3508_4(4, sp::RM_Motors::M3508, 14.9f);
sp::SuperCap super_cap(sp::SuperCapMode::AUTOMODE);
sp::Mecanum car(
  0.077, 0.165, 0.185, false, false, true, true);  //涉及是否换向问题，轮子打架的主要原因

float dt = 0.001f;
float kp = 0.5f, ki = 0.05f, kd = 0.001f;  //改过
float max_out = 3.0f, max_iout = 0.1f;     //查一下
float alpha = 0.5f;
bool angular = false;  //非常关键，不能角度控制
bool dynamic = false;

float P1 = 0.0;
float P2 = 0.0;
float P3 = 0.0;
float P4 = 0.0;
float Pa = 0.0;
float k1 = 2.3;
float k2 = 0.007;  //刚改过
float k3 = 1.8;    //
float Pe = 0.0;
float out10 = 0.0;
float out20 = 0.0;
float out30 = 0.0;
float out40 = 0.0;
float out_10 = 0.0;
float out_20 = 0.0;
float out_30 = 0.0;
float out_40 = 0.0;
float vm = 4;
float wm = 7;

float vx = 0;
float vy = 0;
float wz = 0;

extern sp::PM02 pm02;

sp::PID motor_3508_10(dt, kp, ki, kd, max_out, max_iout, alpha, angular, dynamic);
sp::PID motor_3508_20(dt, kp, ki, kd, max_out, max_iout, alpha, angular, dynamic);
sp::PID motor_3508_30(dt, kp, ki, kd, max_out, max_iout, alpha, angular, dynamic);
sp::PID motor_3508_40(dt, kp, ki, kd, max_out, max_iout, alpha, angular, dynamic);

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef * hcan)
{
  auto stamp_ms = osKernelSysTick();

  while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0) {
    if (hcan == &hcan2) {
      can2.recv();

      if (can2.rx_id == motor_3508_1.rx_id) motor_3508_1.read(can2.rx_data, stamp_ms);
      if (can2.rx_id == motor_3508_2.rx_id) motor_3508_2.read(can2.rx_data, stamp_ms);
      if (can2.rx_id == motor_3508_3.rx_id) motor_3508_3.read(can2.rx_data, stamp_ms);
      if (can2.rx_id == motor_3508_4.rx_id) motor_3508_4.read(can2.rx_data, stamp_ms);
      if (can2.rx_id == super_cap.rx_id) super_cap.read(can2.rx_data, stamp_ms);
    }
  }
}

extern "C" void control_task()
{
  can2.config();
  can2.start();
  super_cap.write(
    can2.tx_data, pm02.robot_status.chassis_power_limit, pm02.power_heat.buffer_energy,
    pm02.robot_status.power_management_chassis_output);

  while (true) {
    //接收遥控器消息
    remote.request();

    if (remote.sw_r == sp::DBusSwitchMode::MID) {
      vy = -vm * (remote.ch_lh);
      vx = vm * (remote.ch_lv);
      wz = -wm * (remote.ch_rh);  //注意一下单位，rad,m

      car.calc(vx, vy, wz);
      motor_3508_10.calc(car.speed_rf, motor_3508_1.speed);  //调用
      out10 = motor_3508_10.out;
      motor_3508_20.calc(car.speed_lf, motor_3508_2.speed);
      out20 = motor_3508_20.out;
      motor_3508_30.calc(car.speed_lr, motor_3508_3.speed);  //调用
      out30 = motor_3508_30.out;
      motor_3508_40.calc(car.speed_rr, motor_3508_4.speed);  //调用
      out40 = motor_3508_40.out;

      P1 = (motor_3508_1.speed) * (out10) + k1 * (out10) * (out10) +
           k2 * (motor_3508_1.speed) * (motor_3508_1.speed) + k3;
      P2 = (motor_3508_2.speed) * (out20) + k1 * (out20) * (out20) +
           k2 * (motor_3508_2.speed) * (motor_3508_2.speed) + k3;

      P3 = (motor_3508_3.speed) * (out30) + k1 * (out30) * (out30) +
           k2 * (motor_3508_3.speed) * (motor_3508_3.speed) + k3;

      P4 = (motor_3508_4.speed) * (out40) + k1 * (out40) * (out40) +
           k2 * (motor_3508_4.speed) * (motor_3508_4.speed) + k3;

      Pe = P1 + P2 + P3 + P4;  //算期待功率

      if (remote.sw_l == sp::DBusSwitchMode::MID) {  //左杆中

        if (Pe > pm02.robot_status.chassis_power_limit) {
          float t1 = (motor_3508_1.speed) * (out10) + (motor_3508_2.speed) * (out20) +
                     (motor_3508_3.speed) * (out30) + (motor_3508_4.speed) * (out40);

          float t2 = (out10) * (out10) + (out20) * (out20) + (out30) * (out30) + (out40) * (out40);
          float t3 = (motor_3508_1.speed) * (motor_3508_1.speed) +
                     (motor_3508_2.speed) * (motor_3508_2.speed) +
                     (motor_3508_3.speed) * (motor_3508_3.speed) +
                     (motor_3508_4.speed) * (motor_3508_4.speed);
          //要调k值来拟合

          float k =
            (-t1 +
             sqrt(t1 * t1 - 4 * k1 * t2 * (k2 * t3 + k3 - pm02.robot_status.chassis_power_limit))) /
            (2 * k1 * t2);
          out10 = out10 * k;
          out20 = out20 * k;
          out30 = out30 * k;
          out40 = out40 * k;
        }

        motor_3508_1.cmd(out10);
        motor_3508_2.cmd(out20);
        motor_3508_3.cmd(out30);
        motor_3508_4.cmd(out40);
        Pa = -super_cap.power_out + super_cap.power_in;
      }
      else if (remote.sw_l == sp::DBusSwitchMode::UP) {  //左档上
                                                         //电容放电

        float t1 = (motor_3508_1.speed) * (out10) + (motor_3508_2.speed) * (out20) +
                   (motor_3508_3.speed) * (out30) + (motor_3508_4.speed) * (out40);

        float t2 = (out10) * (out10) + (out20) * (out20) + (out30) * (out30) + (out40) * (out40);
        float t3 = (motor_3508_1.speed) * (motor_3508_1.speed) +
                   (motor_3508_2.speed) * (motor_3508_2.speed) +
                   (motor_3508_3.speed) * (motor_3508_3.speed) +
                   (motor_3508_4.speed) * (motor_3508_4.speed);
        //要调k值来拟合
        if (Pe > 120.0f && super_cap.voltage > 3.0f) {  //电容有电
          float k = (-t1 + sqrt(t1 * t1 - 4 * k1 * t2 * (k2 * t3 + k3 - 120))) / (2 * k1 * t2);
          out10 = out10 * k;
          out20 = out20 * k;
          out30 = out30 * k;
          out40 = out40 * k;
        }
        else if (Pe > 120.0f && super_cap.voltage <= 3.0f) {  //电容耗尽，不超pm20中上限
          float k = (-t1 + sqrt(t1 * t1 - 4 * k1 * t2 * (k2 * t3 + k3 - 80))) / (2 * k1 * t2);
          out10 = out10 * k;
          out20 = out20 * k;
          out30 = out30 * k;
          out40 = out40 * k;
        }

        motor_3508_1.cmd(out10);
        motor_3508_2.cmd(out20);
        motor_3508_3.cmd(out30);
        motor_3508_4.cmd(out40);
        Pa = -super_cap.power_out + super_cap.power_in;
      }
    }

    else if (remote.sw_r == sp::DBusSwitchMode::DOWN) {
      motor_3508_1.cmd(0.0);
      motor_3508_2.cmd(0.0);
      motor_3508_3.cmd(0.0);
      motor_3508_4.cmd(0.0);
    }

    motor_3508_1.write(can2.tx_data);
    motor_3508_2.write(can2.tx_data);
    motor_3508_3.write(can2.tx_data);
    motor_3508_4.write(can2.tx_data);

    can2.send(motor_3508_1.tx_id);
    can2.send(motor_3508_2.tx_id);
    can2.send(motor_3508_3.tx_id);
    can2.send(motor_3508_4.tx_id);

    osDelay(1);
  }
}
