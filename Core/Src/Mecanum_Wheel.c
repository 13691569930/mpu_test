#include "motor.h"
#include "stm32f4xx_hal_uart.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>
#include "stdio.h"
#include <main.h>
#include "stm32f4xx_hal.h"
#include "Mecanum_Wheel.h"

// 定义UART句柄（左前=USART2，右前=UART3,左后=USART4,右后=UART5）
#define Slave_UART  &huart2


//定义ID
#define LF 1
#define RF 2
#define LR 3
#define RR 4
#define cmd_id 1

MecanumWheel mecanum = {
    .wheel_radius = 0.05f, // 轮子半径
    .robot_length = 0.3f,  // 机器人长度
    .robot_width = 0.2f,    // 机器人宽度
    .vx = 1.0f, // 机器人在x方向的速度（前后）
};


//以下为速度解算



motor_command motor_cmd;    // 电机指令结构体
motor_feedback motor_fb;    // 电机反馈结构体




void Mecanum_Init(){
    //1. 初始化所有电机（速度环）
    Motor_Init_All(&motor_fb);

    //2. 设置电机ID
    motor_cmd.id_lf = LF; // 左前电机ID
    motor_cmd.id_rf = RF; // 右前电机ID
    motor_cmd.id_lr = LR; // 左后电机ID
    motor_cmd.id_rr = RR; // 右后电机ID

    //3. 设置电机模式为速度环
    motor_cmd.mode_lf = 2; // 左前电机模式
    motor_cmd.mode_rf = 2; // 右前电机模式
    motor_cmd.mode_lr = 2; // 左后电机模式
    motor_cmd.mode_rr = 2; // 右后电机模式

    Motor_SetMode(Slave_UART, LF, 2, &motor_fb);
    Motor_SetMode(Slave_UART, RF, 2, &motor_fb);
    Motor_SetMode(Slave_UART, LR, 2, &motor_fb);
    Motor_SetMode(Slave_UART, RR, 2, &motor_fb);
}

void Mecanum_CalculateWheelSpeeds(float vx, float vy, float vz, float* wheel_speeds) {
    float L = mecanum.robot_length;
    float W = mecanum.robot_width;
    float R = mecanum.wheel_radius;

    // 计算每个轮子的速度（单位：rpm）
    wheel_speeds[0] = (1/R) * (vx - vy - (L + W) * vz) * 60 / (2 * 3.14159f); // 左前
    wheel_speeds[1] = (1/R) * (vx + vy + (L + W) * vz) * 60 / (2 * 3.14159f); // 右前
    wheel_speeds[2] = (1/R) * (vx + vy - (L + W) * vz) * 60 / (2 * 3.14159f); // 左后
    wheel_speeds[3] = (1/R) * (vx - vy + (L + W) * vz) * 60 / (2 * 3.14159f); // 右后
}

void Mecanum_SetWheelSpeeds(float* wheel_speeds) {
    // 设置左前轮速度
    motor_cmd.speed_left_front_set = wheel_speeds[0];
    Motor_SendCommand(Slave_UART, &motor_cmd, LF, &motor_fb);

    // 设置右前轮速度
    motor_cmd.speed_right_front_set = wheel_speeds[1];
    Motor_SendCommand(Slave_UART, &motor_cmd, RF, &motor_fb);

    // 设置左后轮速度
    motor_cmd.speed_left_rear_set = wheel_speeds[2];
    Motor_SendCommand(Slave_UART, &motor_cmd, LR, &motor_fb);

    // 设置右后轮速度
    motor_cmd.speed_right_rear_set = wheel_speeds[3];
    Motor_SendCommand(Slave_UART, &motor_cmd, RR, &motor_fb);
}



void Mecanum_Drive(float vx, float vy, float vz) {
    float wheel_speeds[4];
    Mecanum_CalculateWheelSpeeds(vx, vy, vz, wheel_speeds);
    Mecanum_SetWheelSpeeds(wheel_speeds);
}


//




