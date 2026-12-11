#include "pca9685.h"
#include "bsp_i2c.h"
#include "bsp_uart.h"

/* 所有寄存器访问都走 bsp_i2c 封装：
 *   - 失败自动计数（Bsp_I2c_ErrorCount(BSP_I2C1)）
 *   - HAL 超时卡 BUSY 时自动 DeInit+Init
 *   - 总线被拉死时可在主循环调 Bsp_I2c_BusRecover(BSP_I2C1)
 * 阻塞式，只能在主循环上下文调用。 */

static HAL_StatusTypeDef st_of(bool ok)
{
    return ok ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef PCA9685_WriteByte(uint8_t reg, uint8_t val)
{
    return st_of(Bsp_I2c_MemWrite(BSP_I2C1, PCA9685_ADDR, reg, &val, 1U));
}

static HAL_StatusTypeDef PCA9685_ReadByte(uint8_t reg, uint8_t *val)
{
    return st_of(Bsp_I2c_MemRead(BSP_I2C1, PCA9685_ADDR, reg, val, 1U));
}

HAL_StatusTypeDef PCA9685_Init(I2C_HandleTypeDef *hi2c)
{
    HAL_StatusTypeDef st;
    uint8_t prescale;
    uint8_t mode1;
    uint8_t chk;

    (void)hi2c;   /* 总线由 bsp_i2c 固定为 I2C1，保留形参兼容旧接口 */

    prescale = (uint8_t)(25000000.0f / (4096.0f * SERVO_FREQ) - 1.0f + 0.5f);

    st = PCA9685_WriteByte(PCA9685_MODE1, PCA9685_MODE1_SLEEP | PCA9685_MODE1_ALLCALL);
    if (st != HAL_OK) return st;
    HAL_Delay(2);

    st = PCA9685_WriteByte(PCA9685_PRESCALE, prescale);
    if (st != HAL_OK) return st;

    st = PCA9685_WriteByte(PCA9685_MODE1,
                           PCA9685_MODE1_SLEEP | PCA9685_MODE1_AI | PCA9685_MODE1_ALLCALL);
    if (st != HAL_OK) return st;
    HAL_Delay(2);

    st = PCA9685_WriteByte(PCA9685_MODE1, PCA9685_MODE1_AI | PCA9685_MODE1_ALLCALL);
    if (st != HAL_OK) return st;
    HAL_Delay(5);

    mode1 = PCA9685_MODE1_RESTART | PCA9685_MODE1_AI | PCA9685_MODE1_ALLCALL;
    st = PCA9685_WriteByte(PCA9685_MODE1, mode1);
    if (st != HAL_OK) return st;

    /* 回读校验：I2C1 上真的有一颗 PCA9685 在应答 */
    st = PCA9685_ReadByte(PCA9685_MODE1, &chk);
    if (st != HAL_OK) return st;

    st = PCA9685_WriteByte(PCA9685_MODE2, 0x04);
    if (st != HAL_OK) return st;

    for (uint8_t ch = 0; ch < 16; ch++) {
        st = PCA9685_SetPWM(ch, 0, 0);
        if (st != HAL_OK) return st;
    }
    return HAL_OK;
}

HAL_StatusTypeDef PCA9685_SetPWM(uint8_t channel, uint16_t on, uint16_t off)
{
    uint8_t buf[4];

    if (channel > 15)  return HAL_ERROR;
    if (on  > 0x0FFF)  on  = 0x0FFF;
    if (off > 0x0FFF)  off = 0x0FFF;

    uint8_t reg = PCA9685_LED0_ON_L + channel * 4;
    buf[0] = (uint8_t)(on & 0xFF);
    buf[1] = (uint8_t)(on >> 8);
    buf[2] = (uint8_t)(off & 0xFF);
    buf[3] = (uint8_t)(off >> 8);

    /* 走校验写：I2C 错一位不会报错，写歪的 LED 寄存器会让舵机收到
     * 非法脉宽（窄脉冲 / 反相 / 全高），定角度舵机会失去参考单向狂转。 */
    return st_of(Bsp_I2c_MemWriteVerified(BSP_I2C1, PCA9685_ADDR, reg, buf, 4U));
}

HAL_StatusTypeDef PCA9685_SetServoAngle(uint8_t channel, uint8_t angle)
{
    if (angle > 180) angle = 180;
    uint16_t pwm = SERVO_MIN_PWM +(uint16_t)(((uint32_t)(SERVO_MAX_PWM - SERVO_MIN_PWM) * angle) / 180);
    return PCA9685_SetPWM(channel, 0, pwm);
}

bool PCA9685_GetPWM(uint8_t channel, uint16_t *off)
{
    uint8_t rb[2];

    if ((channel > 15U) || (off == NULL)) return false;

    if (!Bsp_I2c_MemRead(BSP_I2C1, PCA9685_ADDR,
                         (uint8_t)(PCA9685_LED0_OFF_L + channel * 4U), rb, 2U)) {
        return false;
    }

    *off = (uint16_t)((uint16_t)rb[0] | ((uint16_t)rb[1] << 8));
    return true;
}

/* 只读检查，不动寄存器。放在主循环里每 500ms 调一次，
 * 一旦芯片被复位 / 被误写，就能在 0.5s 内被发现并整板重来。 */
uint8_t PCA9685_HealthCheck(void)
{
    uint8_t mode1    = 0U;
    uint8_t prescale = 0U;
    uint8_t want     = (uint8_t)(25000000.0f / (4096.0f * SERVO_FREQ) - 1.0f + 0.5f);

    if (!Bsp_I2c_MemRead(BSP_I2C1, PCA9685_ADDR, PCA9685_MODE1, &mode1, 1U)) {
        return 0U;
    }
    if (!Bsp_I2c_MemRead(BSP_I2C1, PCA9685_ADDR, PCA9685_PRESCALE, &prescale, 1U)) {
        return 0U;
    }

    if (mode1 & PCA9685_MODE1_SLEEP)  return 0U;   /* 睡了：所有输出停摆 */
    if (!(mode1 & PCA9685_MODE1_AI))  return 0U;   /* 自增没了：多字节写会错位 */
    if (prescale != want)             return 0U;   /* 频率被打回默认 200Hz */

    return 1U;
}
