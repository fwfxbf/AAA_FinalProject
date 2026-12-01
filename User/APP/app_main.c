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
static uint32_t s_last_ms = 0;
int16_t ly2vx;
int16_t lx2vy;
int16_t rx2w;
TrackState s_trackstate;
const char* TrackStateStr[] = {"NORMAL", "JUNCTION", "TURNING", "LOST", "STOP"};
uint8_t s_sensor_online;
int16_t s_err;


AppMode mode = MODE_IDLE;

void App_Init(void)
{
  Bsp_TIM_INIT();
  Bsp_I2c_Init(BSP_I2C1);
  Bsp_I2c_Init(BSP_I2C2);

  Chassis_Init();
  Track_Init();
  App_Mode_Init();
}

void App_Loop(void)
{
  App_Mode_Update();                /* 更新模式 */
  mode = App_Mode_Get();
  s_state_ms = Bsp_GetMs();

  if (s_state_ms - s_last_ms >= 10)
  {

    const Padstate *p = Pad_Get();
    ly2vx = p->ly / 320;
    lx2vy = p->lx / -320;
    rx2w  = p->rx / -1320;   /* 手柄数据转速度 */


    switch (mode)           /* 主逻辑 */
    {
      case MODE_IDLE:                    /* 停止 */
        Chassis_Stop();
        break;


      case MODE_TRACK:                   /* 循迹 */
        Track_Task();

        s_trackstate = Track_GetState();
        // int8_t s_raw = Track_GetRaw();
        s_err = Track_GetError();
        s_sensor_online = Track_IsOnLine();

        Bsp_Printf("[TRACK] state:%s online:%d error:%d\r\n", TrackStateStr[s_trackstate], s_sensor_online, s_err);
        break;


      case MODE_REMOTE:                  /* 遥控底盘 */
        Chassis_SetVelocity(ly2vx, lx2vy, rx2w);
        Chassis_Task();
        Bsp_Printf("[REMOTE] vx:%d vy:%d w:%d\r\n", ly2vx, lx2vy, rx2w);

        break;


      case MODE_ARM:                     /* 遥控机械臂 */
        Bsp_Printf("[ARM] ");

      break;
    }
    s_last_ms = s_state_ms;
  }
}