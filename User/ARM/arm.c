#include "arm.h"
#include "i2c.h"
#include "pca9685.h"
#include "bsp_time.h"
#include "bsp_uart.h"   

#define ARM_I2C_HANDLE   (&hi2c1)

/* ================== 关节配置 ================== */

typedef struct {
    uint8_t  channel;
    uint16_t min_pwm;
    uint16_t max_pwm;
    uint16_t stop_pwm;
    int16_t  deg_min;
    int16_t  deg_max;
    uint8_t  invert;
    uint8_t  continuous;
} JointCfg;

static const JointCfg s_joint[ARM_JOINTS] = {
    /* ch  min  max  stop  deg_min deg_max inv cont  关节                    */
    {  0, 102, 512,   0,   -90,     90,    0, 0 },  /* J_BASE     底座回转   */
    {  6, 102, 512,   0,   -90,     90,    0, 0 },  /* J_SHOULDER 大臂（ch1 故障已避开） */
    {  2, 102, 512,   0,   -90,     90,    0, 0 },  /* J_ELBOW    小臂       */
    {  3, 102, 512,   0,   -90,     90,    0, 0 },  /* J_WRIST_P  腕俯仰     */
    {  4, 102, 512,   0,   -90,     90,    0, 0 },  /* J_WRIST_R  腕回转     */
    {  5, 260, 470, 368,   -90,     90,    0, 1 },  /* J_GRIPPER  丝杠夹爪（360°连续） */
};

static const int16_t s_home[ARM_JOINTS] = { 0, 30, -60, 0, 0, 0 };

/* ================== 运行时状态 ================== */

typedef struct {
    int16_t  cur;          
    int16_t  from;
    int16_t  to;
    uint16_t total_ms;     
    uint16_t elapsed_ms;   
    uint8_t  active;
} JointState;

static JointState s_js[ARM_JOINTS];
static uint32_t   s_last_ms     = 0;
static uint8_t    s_initialized = 0;

/* 摇杆目标缓存：单位 0.01°（deg × 100）。 */
static int32_t    s_target_cd[ARM_JOINTS];

/* 手柄运行时状态 */
static uint32_t   s_last_buttons = 0;
static uint32_t   s_pad_last_ms  = 0;
static int32_t    s_rate_acc[ARM_JOINTS];   /* 0.01° 增量累加器 */

/* ================== 动作组 ================== */

typedef struct {
    const int16_t pose[ARM_JOINTS];
    uint16_t      ms;
} ActionStep;

static const ActionStep s_act_grab[] = {
    { {   0, -30,  50,  20,   0,  90 },  800 },   
    { {   0, -30,  50,  20,   0, -90 }, 1000 },   /* 闭合夹爪 */
    { {   0,  30, -60,   0,   0,   0 },  900 },   
};

static const ActionStep s_act_release[] = {
    { {   0, -30,  50,  20,   0,   0 },  800 },
    { {   0, -30,  50,  20,   0,  90 }, 1000 },   /* 张开夹爪 */
    { {   0,  30, -60,   0,   0,   0 },  900 },
};

static const ActionStep s_act_home[] = {
    { {   0,  30, -60,   0,   0,   0 }, 1000 },
};

typedef struct {
    const ActionStep *steps;
    uint8_t           count;
} ActionDef;

static const ActionDef s_actions[ARM_ACTION_COUNT] = {
    { s_act_grab,    (uint8_t)(sizeof(s_act_grab)    / sizeof(s_act_grab[0]))    },
    { s_act_release, (uint8_t)(sizeof(s_act_release) / sizeof(s_act_release[0])) },
    { s_act_home,    (uint8_t)(sizeof(s_act_home)    / sizeof(s_act_home[0]))    },
};

static const ActionDef *s_playing   = 0;
static uint8_t          s_play_step = 0;
static uint16_t         s_play_elapsed = 0;

/* ================== 内部辅助 ================== */

static int16_t clamp_i16(int16_t v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void Arm_WriteJoint(uint8_t idx, int16_t val)
{
    const JointCfg *c = &s_joint[idx];
    int16_t out = c->invert ? (int16_t)(-val) : val;
    int32_t pwm;

    if (c->continuous) {
        if (out == 0) {
            pwm = (int32_t)c->stop_pwm;
        } else if (out > 0) {
            pwm = (int32_t)c->stop_pwm -
                  ((int32_t)(c->stop_pwm - c->min_pwm) * out) / 90;
        } else {
            pwm = (int32_t)c->stop_pwm +
                  ((int32_t)(c->max_pwm - c->stop_pwm) * (-out)) / 90;
        }
    } else {
        int32_t span = (int32_t)c->max_pwm - (int32_t)c->min_pwm;
        int32_t mid  = (int32_t)c->min_pwm + span / 2;
        pwm = mid + (span * (int32_t)out) / 180;
    }

    pwm = clamp_i16((int16_t)pwm, (int16_t)c->min_pwm, (int16_t)c->max_pwm);
    PCA9685_SetPWM(c->channel, 0, (uint16_t)pwm);
}

static void Arm_StartJoint(uint8_t idx, int16_t deg, uint16_t ms)
{
    JointState *st = &s_js[idx];
    const JointCfg *c = &s_joint[idx];

    deg = clamp_i16(deg, c->deg_min, c->deg_max);

    st->from = st->cur;
    st->to   = deg;

    if (c->continuous) {
        st->cur = deg;
        if (deg == 0 || ms == 0) {          
            st->active      = 0;
            st->elapsed_ms  = 0;
            st->total_ms    = 0;
            Arm_WriteJoint(idx, 0);
            return;
        }
        st->elapsed_ms = 0;
        st->total_ms   = ms;
        st->active     = 1;
        Arm_WriteJoint(idx, deg);           
        return;
    }

    s_target_cd[idx] = (int32_t)deg * 100;

    if (ms == 0 || deg == st->from) {
        st->cur         = deg;
        st->active      = 0;
        st->elapsed_ms  = 0;
        st->total_ms    = 0;
        Arm_WriteJoint(idx, deg);
        return;
    }

    st->elapsed_ms = 0;
    st->total_ms   = ms;
    st->active     = 1;
}

static uint8_t Arm_AllSettled(void)
{
    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
        if (s_js[i].active) return 0;
    }
    return 1;
}

static void Arm_SyncTargetCache(void)
{
    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
        s_target_cd[i] = (int32_t)s_js[i].cur * 100;
    }
}

/* ================== 对外接口 ================== */

void Arm_Init(void)
{
    if (PCA9685_Init(ARM_I2C_HANDLE) != HAL_OK) {
        Bsp_Printf("[ARM] PCA9685 初始化失败，请检查 I2C1 接线与地址\r\n");
        return;
    }

    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
        s_js[i].cur        = s_home[i];
        s_js[i].from       = s_home[i];
        s_js[i].to         = s_home[i];
        s_js[i].active     = 0;
        s_js[i].elapsed_ms = 0;
        s_js[i].total_ms   = 0;
        Arm_WriteJoint(i, s_home[i]);
    }

    Arm_SyncTargetCache();

    s_playing      = 0;
    s_play_step    = 0;
    s_play_elapsed = 0;
    s_last_ms      = Bsp_GetMs();
    s_pad_last_ms  = Bsp_GetMs();
    s_last_buttons = 0;
    for (uint8_t i = 0; i < ARM_JOINTS; i++) s_rate_acc[i] = 0;

    s_initialized  = 1;

    Bsp_Printf("[ARM] 初始化完毕\r\n");
}

void Arm_MoveJoint(ArmJoint j, int16_t deg, uint16_t ms)
{
    if (!s_initialized) return;
    if ((uint8_t)j >= ARM_JOINTS) return;

    s_playing = 0;   

    Arm_StartJoint((uint8_t)j, deg, ms);
}

void Arm_MoveTo(const int16_t target[ARM_JOINTS], uint16_t ms)
{
    if (!s_initialized || target == 0) return;

    s_playing = 0;

    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
        Arm_StartJoint(i, target[i], ms);
    }
}

void Arm_PlayAction(uint8_t action_id)
{
    if (!s_initialized) return;
    if (action_id >= ARM_ACTION_COUNT) return;

    s_playing      = &s_actions[action_id];
    s_play_step    = 0;
    s_play_elapsed = 0;

    const ActionStep *s = &s_playing->steps[0];
    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
        Arm_StartJoint(i, s->pose[i], s->ms);
    }
}

bool Arm_IsBusy(void)
{
    if (!s_initialized) return false;
    if (s_playing != 0)  return true;
    return !Arm_AllSettled();
}

int16_t Arm_GetJoint(ArmJoint j)
{
    if ((uint8_t)j >= ARM_JOINTS) return 0;
    return s_js[(uint8_t)j].cur;
}

void Arm_Stop(void)
{
    if (!s_initialized) return;

    s_playing = 0;

    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
        if (s_joint[i].continuous) {
            s_js[i].active = 0;
            s_js[i].cur    = 0;
            Arm_WriteJoint(i, 0);          
        } else {
            int16_t hold = s_js[i].cur;    
            s_js[i].active = 0;
            Arm_WriteJoint(i, hold);
        }
    }
    Arm_SyncTargetCache();
}

void Arm_Tick(void)
{
    if (!s_initialized) return;

    uint32_t now = Bsp_GetMs();
    uint32_t dt  = now - s_last_ms;
    s_last_ms    = now;

    if (dt == 0) return;
    if (dt > 100U) dt = 100U;

    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
        JointState *st = &s_js[i];
        if (!st->active) continue;

        st->elapsed_ms = (uint16_t)(st->elapsed_ms + dt);

        if (s_joint[i].continuous) {
            if (st->elapsed_ms >= st->total_ms) {
                st->active = 0;
                st->cur    = 0;
                Arm_WriteJoint(i, 0);
            }
            continue;
        }

        if (st->elapsed_ms >= st->total_ms) {
            st->cur    = st->to;           
            st->active = 0;
        } else {
            int32_t span = (int32_t)st->to - (int32_t)st->from;
            int32_t v    = (int32_t)st->from +
                           (span * (int32_t)st->elapsed_ms) / (int32_t)st->total_ms;
            st->cur = (int16_t)v;
        }
        Arm_WriteJoint(i, st->cur);
    }

    if (s_playing != 0) {
        s_play_elapsed = (uint16_t)(s_play_elapsed + dt);

        if (Arm_AllSettled() && s_play_elapsed >= s_playing->steps[s_play_step].ms) {
            s_play_step++;
            s_play_elapsed = 0;
            if (s_play_step >= s_playing->count) {
                s_playing = 0;                 
            } else {
                const ActionStep *s = &s_playing->steps[s_play_step];
                for (uint8_t i = 0; i < ARM_JOINTS; i++) {
                    Arm_StartJoint(i, s->pose[i], s->ms);
                }
            }
        }
    }
}

/* ================== 手柄映射 ================== */
/* *   左摇杆 X / Y   -> J_BASE / J_SHOULDER   速度控制 */
/*  右摇杆 X / Y   -> J_ELBOW / J_WRIST_P   速度控制    */
/*   LB / RB        -> J_WRIST_R  步进 ∓10°             */
/*   LT / RT        -> J_GRIPPER  模拟量速度控制（深度=速度）*/
/*   A / B / Y      -> 动作组 GRAB / RELEASE / HOME     */
/*   X              -> 急停（冻结所有关节）             */

#define PAD_STICK_DEADZONE   3000      /* 摇杆死区（假设轴范围 ±32768） */
#define PAD_STICK_RATE       60        /* 满偏速度 deg/s */
#define PAD_GRIP_DEADZONE    20        /* 扳机死区，0~255 */
#define PAD_GRIP_RATE        90        /* 扳机满偏对应的运转指令（±90） */
#define PAD_GRIP_MIN_SPEED   20        /* 夹爪最小启动速度，防电机堵转不转 */
#define PAD_WRIST_STEP       10        /* LB/RB 每次步进的度数 */

static int16_t Pad_AxisToRate(int16_t axis)
{
    if (axis > -PAD_STICK_DEADZONE && axis < PAD_STICK_DEADZONE) return 0;
    return (int16_t)((int32_t)axis * PAD_STICK_RATE / 32768);
}

void Arm_ApplyPad(const Padstate *pad)
{
    if (!s_initialized || pad == 0) return;

    uint32_t btn   = pad->buttons;
    uint32_t rise  = btn & ~s_last_buttons;
    s_last_buttons = btn;

    if (rise & PAD_X) { Arm_Stop(); return; }
    if (rise & PAD_A) { Arm_PlayAction(ARM_ACTION_GRAB);    return; }
    if (rise & PAD_B) { Arm_PlayAction(ARM_ACTION_RELEASE); return; }
    if (rise & PAD_Y) { Arm_PlayAction(ARM_ACTION_HOME);    return; }

    if (s_playing != 0) {
        s_pad_last_ms = Bsp_GetMs();
        return;
    }

    /* 计算本帧 dt */
    uint32_t now  = Bsp_GetMs();
    uint32_t dt   = now - s_pad_last_ms;
    s_pad_last_ms = now;
    if (dt > 100U) dt = 100U;
    if (dt == 0U)  dt = 1U;

    /* ---------- 摇杆速度控制 4 个关节 ---------- */
    const int16_t axes[4] = { pad->lx, pad->ly, pad->rx, pad->ry };
    const ArmJoint js[4]  = { J_BASE, J_SHOULDER, J_ELBOW, J_WRIST_P };

    for (uint8_t k = 0; k < 4; k++) {
        uint8_t idx  = (uint8_t)js[k];
        int16_t rate = Pad_AxisToRate(axes[k]);

        if (rate == 0) {
            s_rate_acc[idx] = 0;
            continue;
        }

        int32_t inc      = s_rate_acc[idx] + (int32_t)rate * (int32_t)dt;
        int32_t delta_cd = inc / 10;
        s_rate_acc[idx]  = inc - delta_cd * 10;
        if (delta_cd == 0) continue;

        int32_t lo = (int32_t)s_joint[idx].deg_min * 100;
        int32_t hi = (int32_t)s_joint[idx].deg_max * 100;

        int32_t next = s_target_cd[idx] + delta_cd;
        if (next < lo) next = lo;
        if (next > hi) next = hi;

        if (next == s_target_cd[idx]) continue;
        s_target_cd[idx] = next;

        int16_t deg    = (int16_t)(next / 100);
        JointState *st = &s_js[idx];
        st->cur        = deg;
        st->from       = deg;
        st->to         = deg;
        st->active     = 0;
        st->elapsed_ms = 0;
        st->total_ms   = 0;
        Arm_WriteJoint(idx, deg);
    }

    /* ---------- 腕回转 步进 ---------- */
    if (rise & PAD_LB) {
        uint8_t w  = (uint8_t)J_WRIST_R;
        int16_t cur_deg = (int16_t)(s_target_cd[w] / 100);
        int16_t next = clamp_i16((int16_t)(cur_deg - PAD_WRIST_STEP),
                                 s_joint[w].deg_min, s_joint[w].deg_max);
        Arm_MoveJoint(J_WRIST_R, next, 150);
    }
    if (rise & PAD_RB) {
        uint8_t w  = (uint8_t)J_WRIST_R;
        int16_t cur_deg = (int16_t)(s_target_cd[w] / 100);
        int16_t next = clamp_i16((int16_t)(cur_deg + PAD_WRIST_STEP),
                                 s_joint[w].deg_min, s_joint[w].deg_max);
        Arm_MoveJoint(J_WRIST_R, next, 150);
    }

    /* ---------- 夹爪 连续旋转：扳机深度 = 速度，直接写 PWM ----------
     * 不再走 Arm_MoveJoint 的 "运转 ms 后归零"，避免每帧重计时造成的顿挫。
     * RT → 负向（闭合抓取）    LT → 正向（张开）
     */
    {
        int16_t grip_speed = 0;

        if (pad->rt > PAD_GRIP_DEADZONE) {
            grip_speed = (int16_t)((int32_t)pad->rt * PAD_GRIP_RATE / 255);
            if (grip_speed < PAD_GRIP_MIN_SPEED) grip_speed = PAD_GRIP_MIN_SPEED;
            grip_speed = (int16_t)(-grip_speed);           /* RT: 闭合 */
        } else if (pad->lt > PAD_GRIP_DEADZONE) {
            grip_speed = (int16_t)((int32_t)pad->lt * PAD_GRIP_RATE / 255);
            if (grip_speed < PAD_GRIP_MIN_SPEED) grip_speed = PAD_GRIP_MIN_SPEED;
            /* LT: 张开 */
        }

        JointState *gst = &s_js[(uint8_t)J_GRIPPER];
        if (gst->cur != grip_speed || gst->active) {
            gst->active     = 0;
            gst->cur        = grip_speed;
            gst->from       = grip_speed;
            gst->to         = grip_speed;
            gst->elapsed_ms = 0;
            gst->total_ms   = 0;
            Arm_WriteJoint((uint8_t)J_GRIPPER, grip_speed);
        }
    }
}