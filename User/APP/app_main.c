#include "app_main.h"

#include <math.h>
#include <stdlib.h>
#include "app_mode.h"
#include "bsp_time.h"
#include "bsp_uart.h"
#include "bsp_i2c.h"
#include "chassis.h"
#include "track.h"
#include "line_pid.h"
#include "arm.h"
#include "pad.h"
#define KP              0.06f
#define KI              0.0f
#define KD              0.8f
#define TRACK_BASE_VX   64
#define TRACK_TURN_VX   1
#define TRACK_TURN_W    17
#define TRACK_W_MAX     25
#define TRACK_W2VY      0


static AppMode mode = MODE_IDLE;
static AppMode last_mode = MODE_IDLE;
static LinePid_t s_track_pid;
static uint32_t s_state_ms;
static uint32_t s_last_ms = 0;
static uint32_t s_last_log_ms = 0;
static int16_t ly2vx;
static int16_t lx2vy;
static int16_t rx2w;
static int16_t line_vx;
static int16_t line_vy;
static TrackState s_trackstate;
const char* TrackStateStr[] = {"NORMAL", "JUNCTION", "TURNING", "LOST", "STOP"};
static bool s_sensor_online;
static int16_t s_err;



void App_Init(void)
{
  Bsp_TIM_INIT();
  Bsp_I2c_Init(BSP_I2C1);
  Bsp_I2c_Init(BSP_I2C2);

  Chassis_Init();
  Track_Init();
  Arm_Init();
  Arm_EnableOutputs();   /* 初始化没成功就不要打开输出：宁可不转，也别放出未知波形 */
  LinePid_Init(&s_track_pid, KP, KI, KD, (float)TRACK_W_MAX);
  App_Mode_Init();
}

void App_Loop(void)
{
  App_Mode_Update();                /* 更新模式 */
  mode = App_Mode_Get();
  s_state_ms = Bsp_GetMs();

  if (s_state_ms - s_last_ms >= 10U)
  {

    const Padstate *p = Pad_Get();
    // ly2vx = Fwfx((p->ly / 450), 0, (32768 / 450), 30, 100);
    // lx2vy = Fwfx((p->lx / 450), 0, (32768 / 450), 30, 100);
    // rx2w  = p->rx / -1800;   /* 手柄数据转速度 */

    ly2vx = p->ly / 450;
    lx2vy = p->lx / -450;
    rx2w  = p->rx / -1800;   /* 手柄数据转速度 */

    if (mode == MODE_TRACK && last_mode != MODE_TRACK)  Track_Init();
    last_mode = mode;


    switch (mode)           /* 主逻辑 */
    {
      case MODE_IDLE:                                                      /* 停止 */
        Chassis_Stop();
        break;



      case MODE_TRACK:                                                     /* 循迹 */
        Track_Task();

        s_err = Track_GetError();
        int16_t w = 0;
        s_trackstate = Track_GetState();
        // int8_t s_raw = Track_GetRaw();
        s_sensor_online = Track_IsOnLine();

        if (Track_NeedStop())/* 丢线超时：Track 状态机已进入 STOP，底盘跟随停车 */
        {
          Chassis_Stop();
          LinePid_Reset(&s_track_pid);
        }

        else/* 误差 → PID → 角速度与水平方向速度共同修正；前进速度恒定 */
        {
          w = -(int16_t)LinePid_Update(&s_track_pid, s_err, 0.01f);
          //w = Fwfx(-(int16_t)LinePid_Update(&s_track_pid, s_err, 0.01f), 0, 100 * KP, 13, TRACK_W_MAX);
          if (s_trackstate == TRACK_NORMAL)
          {
            line_vx = TRACK_BASE_VX;
            line_vy = TRACK_W2VY * w;
            if (abs(w) > 14)
              line_vx = TRACK_TURN_VX;
          }
          else
          {
            line_vx = TRACK_TURN_VX;
            line_vy = 0;
            if (w > 0)  w = TRACK_TURN_W;
            else if (w == 0) w = 0;
            else        w = -TRACK_TURN_W;
            //w = Fwfx(-(int16_t)LinePid_Update(&s_track_pid, s_err, 0.01f), 0, 100 * KP, 13, 20);
          }
          Chassis_SetVelocity(line_vx, line_vy, w);
        }
        Chassis_Task();
        
        if (s_state_ms - s_last_log_ms >= 200U)
        {
          Bsp_Printf("[TRACK] state:%s online:%d error:%d w:%d\r\n", TrackStateStr[s_trackstate], s_sensor_online, s_err, w);
          s_last_log_ms = s_state_ms;
        }
        break;



      case MODE_REMOTE:                                                    /* 遥控底盘 */
        Chassis_SetVelocity(ly2vx, lx2vy, rx2w);
        Chassis_Task();
        if (s_state_ms - s_last_log_ms >= 200U)
        {
          Bsp_Printf("[REMOTE] vx:%d vy:%d w:%d\r\n", ly2vx, lx2vy, rx2w);
          s_last_log_ms = s_state_ms;
        }
        break;



      case MODE_ARM:                                                       /* 遥控机械臂 */
        Arm_ApplyPad(p);
        Arm_Tick();
        if (s_state_ms - s_last_log_ms >= 500U)
        {
          Bsp_Printf("[ARM] %d, %d, %d, %d, %d, %d i2c_err:%u\r\n",
                     Arm_GetJoint(J_BASE), Arm_GetJoint(J_SHOULDER), Arm_GetJoint(J_ELBOW),
                     Arm_GetJoint(J_WRIST_P), Arm_GetJoint(J_WRIST_R), Arm_GetJoint(J_GRIPPER),
                     (unsigned)Bsp_I2c_ErrorCount(BSP_I2C1));
          s_last_log_ms = s_state_ms;
        }
        break;
    }
    s_last_ms = s_state_ms;
  }
}


int16_t Fwfx(int16_t raw_data, int16_t in_min, int16_t in_max, int16_t out_min, int16_t out_max)
{
  int8_t fx_flag;
  if (raw_data >= 0)  fx_flag = 1;
  else
  {
    fx_flag = -1;
    raw_data = -raw_data;
  }
  int16_t in2out = (out_max - out_min) / (in_max - in_min);
  int16_t out_data = fx_flag * (out_min + (in2out * (raw_data - in_min)));
  return out_data;
}