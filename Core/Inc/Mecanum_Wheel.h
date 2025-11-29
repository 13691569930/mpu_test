#pragma once
#ifndef MECANUM_WHEEL_H
#define MECANUM_WHEEL_H

#include "motor.h"
#include "stm32f4xx_hal_uart.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>
#include "stdio.h"
#include <main.h>
#include "stm32f4xx_hal.h"

typedef struct MecanumWheel {
    float vx; // 机器人在x方向的速度（前后）
    float vy; // 机器人在y方向的速度（左右）
    float vz; // 机器人绕z轴的角速度（旋转）
    float wheel_radius; // 轮子半径
    float robot_length; // 机器人中心到轮子的x距离（前后距离）
    float robot_width;  // 机器人中心到轮组的y距离（左右距离）
} MecanumWheel;




void Mecanum_Init();
void Mecanum_CalculateWheelSpeeds(float vx, float vy, float vz, float* wheel_speeds);
void Mecanum_SetWheelSpeeds(float* wheel_speeds);
void Mecanum_Drive(float vx, float vy, float vz);

#endif // MECANUM_WHEEL_H

