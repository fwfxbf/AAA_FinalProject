#include "app_mode.h"

#include "gpio.h"
#include "bsp_uart.h"
#include "bsp_time.h"
#include "pad.h"
#include "track.h"
#include "chassis.h"
#include "arm.h"
#include "main.h"

/* 当前模式 */
static volatile AppMode current_mode = MODE_IDLE;
static uint32_t s_last_btn = 0;       /* 上一帧按键，用于上升沿 */
static volatile uint32_t key_tick = 0;
static volatile uint8_t key_flag;

/* 初始化 */
void App_Mode_Init(void)
{
  current_mode = MODE_IDLE;
  Chassis_Stop();
  Bsp_Printf("[APP] 初始化完毕\r\n");
}

/* 获取当前模式 */
AppMode App_Mode_Get(void)
{
  return current_mode;
}

/* 切换模式 */
static void App_Mode_Set(AppMode new_mode)
{
  if (current_mode == new_mode)
    return;

  /* 切换模式前先停止底盘 */
  Chassis_Stop();
  Track_Init();
  Arm_Stop();

  current_mode = new_mode;
  
  switch (current_mode)
  {
    case MODE_IDLE:   Bsp_Printf("[MODE] 停止\r\n");       break;
    case MODE_TRACK:  Bsp_Printf("[MODE] 循迹\r\n");       break;
    case MODE_REMOTE: Bsp_Printf("[MODE] 遥控底盘\r\n");   break;
    case MODE_ARM:    Bsp_Printf("[MODE] 遥控机械臂\r\n"); break;
    default:                                              break;
  }
}


/* 模式机更新 */
void App_Mode_Update(void)
{
  const Padstate *pad = Pad_Get();

  /* 1. 手柄掉线保护。
   * 只在"刚掉线"那一下停一次，之前每个主循环都调 Arm_Stop()（6 次阻塞 I2C 写），
   * 会把 I2C1 打满，正好是底座抖动的放大器。 */
  static uint8_t pad_was_alive = 0;
  if (!Pad_IsAlive())
  {
    if (pad_was_alive)
    {
      if (current_mode == MODE_REMOTE)
      {
        App_Mode_Set(MODE_IDLE);
      }
      else if (current_mode == MODE_ARM)
      {
        Arm_Stop();
      }
      pad_was_alive = 0;
    }
    return;
  }
  pad_was_alive = 1;

  /* 2. 判断模式切换按键（上升沿，按一下切一次）
   *   LS -> IDLE   XBOX -> TRACK   VIEW -> REMOTE   MENU -> ARM */
  uint32_t rise = pad->buttons & ~s_last_btn;
  s_last_btn = pad->buttons;

  if (rise & PAD_LS)
  {
    App_Mode_Set(MODE_IDLE);
  }
  else if (rise & PAD_XBOX)
  {
    App_Mode_Set(MODE_TRACK);
  }
  else if (rise & PAD_VIEW)
  {
    App_Mode_Set(MODE_REMOTE);
  }
  else if (rise & PAD_MENU)
  {
    App_Mode_Set(MODE_ARM);
  }

  if (key_flag && (Bsp_GetMs() - key_tick >= 100U))
  {
    key_flag = 0;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_SET)
    {
      HAL_GPIO_WritePin(SERVO_OE_GPIO_Port, SERVO_OE_Pin, GPIO_PIN_SET);
      App_Mode_Set(MODE_IDLE);
    }
  }
}


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_PIN)
{
  if (GPIO_PIN == ESTOP_Pin)
  {
    key_tick = Bsp_GetMs();
    key_flag = 1;
  }
}