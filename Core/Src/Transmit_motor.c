#include "moter.h"
#include "stm32f4xx_hal_uart.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>
#include "stdio.h"
#include <main.h>
#include "stm32f4xx_hal.h"
#include "Mecanum_Wheel.h"
#include "Transmit_motor.h"

//ID定义
#define LF 1
#define RF 2
#define LR 3
#define RR 4

// 定义UART句柄（左前=USART2，右前=UART3,左后=USART4,右后=UART5）
#define UART_LF  &huart2
#define UART_RF  &huart3
#define UART_LR  &huart4
#define UART_RR  &huart5


moter_command motor_cmd_TR;    // 电机指令结构体
moter_feedback motor_fb_TR;    // 电机反馈结构体





// 通信协议定义
#define FRAME_HEADER 0xAA
#define FRAME_FOOTER 0x55

#pragma pack(push, 1)  // 禁止结构体对齐
typedef struct {
    uint8_t header;     // 帧头
    uint8_t cmd;        // 命令字
    uint16_t data_len;  // 数据长度
    uint8_t data[32];   // 数据内容
    uint8_t checksum;   // 校验和
    uint8_t footer;     // 帧尾
} UART_Frame;

typedef struct {
    uint8_t device_id;
    uint16_t sensor_value;
    float temperature;
    uint32_t timestamp;
    uint8_t status;
} SensorData;
#pragma pack(pop)  // 恢复默认对齐

// 计算校验和
uint8_t CalculateChecksum(uint8_t *data, uint16_t length) {
    uint8_t sum = 0;
    for(uint16_t i = 0; i < length; i++) {
        sum += data[i];
    }
    return sum;
}







