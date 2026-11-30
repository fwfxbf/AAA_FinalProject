#include "app_main.h"

#include "app_mode.h"
#include "bsp_time.h"
#include "bsp_uart.h"
#include "bsp_i2c.h"
#include "chassis.h"
#include "track.h"
#include "arm.h"
#include "pad.h"


static uint32_t s_state_ms;
static uint32_t s_last_ms;

AppMode mode = MODE_IDLE;

void App_Init(void)
{
  Bsp_TIM_INIT();
  Bsp_I2c_Init(BSP_I2C1);
  Bsp_I2c_Init(BSP_I2C2);
  Chassis_Init();
  Track_Init();
  App_Mode_Init();
  s_state_ms = Bsp_GetMs();
  s_last_ms = s_state_ms;
}

void App_Loop(void)
{
  App_Mode_Update();              /* 更新模式 */
  mode = App_Mode_Get();
  s_state_ms = Bsp_GetMs();

  if (s_state_ms - s_last_ms >= 10)
  {
    Chassis_Task();
    const Padstate *p = Pad_Get();
    int16_t ly2vy = p->ly / 400;
    int16_t lx2vx = p->lx / 400;
    int16_t rx2w  = p->rx / 1320;

    switch (mode)                   /* 主逻辑 */
    {
      case MODE_IDLE:
        Chassis_Stop();
        break;

      case MODE_TRACK:

        break;

      case MODE_REMOTE:
        Chassis_SetVelocity(lx2vx, ly2vy, rx2w);
        
        break;

      case MODE_ARM:

      break;
    }

    Track_Task();
    int16_t s_error = Track_GetError();
    int8_t s_raw = Track_GetRaw();
    uint8_t s_sensor_alive = Track_IsOnLine();


    Bsp_Printf("[SENSOR] online:%d raw:0x%02X error:%d\r\n",s_sensor_alive, s_raw, s_error);

    s_last_ms = s_state_ms;
  }
}