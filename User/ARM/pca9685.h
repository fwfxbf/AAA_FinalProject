#ifndef __PCA9685_H
#define __PCA9685_H

#include "main.h"
#include <stdbool.h>

#define PCA9685_ADDR      0x40
#define PCA9685_ADDR8     ((uint16_t)(PCA9685_ADDR << 1))   /* 保留给旧代码，新代码用 Bsp_I2c_*（7 位地址） */

#define PCA9685_MODE1     0x00
#define PCA9685_MODE2     0x01
#define PCA9685_PRESCALE  0xFE
#define PCA9685_LED0_ON_L 0x06
#define PCA9685_LED0_OFF_L 0x08


#define PCA9685_MODE1_RESTART  0x80
#define PCA9685_MODE1_EXTCLK   0x40
#define PCA9685_MODE1_AI       0x20
#define PCA9685_MODE1_SLEEP    0x10
#define PCA9685_MODE1_ALLCALL  0x01

#define SERVO_FREQ        50
#define SERVO_MIN_PWM     102
#define SERVO_MAX_PWM     512
#define SERVO_MID_PWM     307

HAL_StatusTypeDef PCA9685_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef PCA9685_SetPWM(uint8_t channel, uint16_t on, uint16_t off);
HAL_StatusTypeDef PCA9685_SetServoAngle(uint8_t channel, uint8_t angle);

/* 板子还活着吗：MODE1 不能睡、AI 必须在、PRESCALE 必须是 50Hz 对应的值。
 * 返回 1 = 正常；0 = 需要 PCA9685_Init() 整板重来。 */
uint8_t PCA9685_HealthCheck(void);

/* 读回某个通道当前输出的 OFF 计数值（脉宽）。
 * 复位后用它把机械臂"捡"回原位：MCU 复位时舵机板没断电，寄存器里
 * 就是复位前的最后一条命令。 */
bool PCA9685_GetPWM(uint8_t channel, uint16_t *off);

#endif
