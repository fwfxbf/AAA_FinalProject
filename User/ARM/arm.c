#include "arm.h"
#include "i2c.h"
#include "pca9685.h"
#include "bsp_time.h"
#include "bsp_uart.h"
#include "bsp_i2c.h"

#define ARM_I2C_HANDLE   (&hi2c1)

/* ---- 安全层 ----
 * I2C 写歪一次、舵机板复位一次，都可能让某个通道一直输出错误波形。
 * 定位舵机吃到非法脉宽会乱抖、丢位置，或被顶到机械死点一直堵转；
 * 连续旋转舵机则会直接失控狂转（本项目夹爪已换成 180° 定位舵机，不再有这种工况）。
 * 下面三个周期把"坏掉的状态"变成"最多错 100ms 就自愈"。 */
#define ARM_REFRESH_MS   100U   /* 无条件全量重写周期 */
#define ARM_HEALTH_MS    500U   /* PCA9685 健康检查周期 */
#define ARM_FAIL_LIMIT   3U     /* 连续失败多少次就切断脉冲 */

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
    {  0, 102, 512,   0,   -30,     30,    1, 0 },  /* J_BASE     底座回转（invert=1 修正方向） */
    {  6, 102, 512,   0,   -90,    90,    1, 0 },  /* J_SHOULDER 大臂（ch1 故障已避开，invert=1 修正方向） */
    {  2, 102, 512,   0,   -90,     90,    0, 0 },  /* J_ELBOW    小臂       */
    {  3, 102, 512,   0,   -90,     90,    0, 0 },  /* J_WRIST_P  腕俯仰     */
    {  4, 102, 512,   0,   -90,     90,    0, 0 },  /* J_WRIST_R  腕回转     */
    {  5, 102, 512,   0,  -ARM_GRIP_LIMIT_DEG, 30, 0, 0 },  /* J_GRIPPER  丝杠夹爪（180°定位舵机，限位 ±60°） */
};

/* 夹爪脉宽参考（50Hz，102/512 ≈ 500/2500us）：
 *   -60°(全夹) -> 171 (~835us)   0°(中位) -> 307 (1500us)   +60°(全开) -> 443 (~2165us)
 * 换舵机 / 改行程只动上面 J_GRIPPER 那一行的 min_pwm / max_pwm 和
 * ARM_GRIP_LIMIT_DEG（arm.h）即可，别的地方都是按角度算的。 */

static const int16_t s_home[ARM_JOINTS] = { 0, 30, -60, 0, 0, 0 };

static const char *const s_joint_name[ARM_JOINTS] = {
    "BASE", "SHOULDER", "ELBOW", "WRIST_P", "WRIST_R", "GRIPPER"
};

/* ================== 预设姿态表（抓取 / 放置固定位置的物块） ================== */
/* 每行 6 个角度，顺序：底座、大臂、小臂、腕俯仰、腕回转、夹爪。
 *   - 串口每 500ms 打印一次当前 6 关节角度，照着抄进来即可。
 *   - 夹爪列：-60 全夹 / 0 半开（中位，不是"停"）/ +60 全开。
 *     想让某个姿态保持夹紧，必须显式写 -60；写 0 会被舵机当场开到半开。
 */
static const int16_t s_pose[ARM_POSE_COUNT][ARM_JOINTS] = {
    /*  base  sh   el   wp   wr  grip */
    {    0,   72,  -60,   0,   0,   0 },   /* 0 HOME    中立位 */
    {  -10,   -7,  -34,  30, -31,   0 },   /* 1 PICK_L  左侧张爪预抓取 */
    {  -45,  -30,   50,  20,   0, -60 },   /* 2 HOLD_L  左侧夹紧 */
    {    0,   30,  -60,   0,   0, -60 },   /* 3 PLACE_L 回中放下（夹爪保持夹紧） */
    {    0,   13,  -40,  39,  43,   0 },   /* 4 PICK_R  右侧张爪预抓取 */
    {   45,  -30,   50,  20,   0, -60 },   /* 5 HOLD_R  右侧夹紧 */
    {    0,   30,  -60,   0,   0,  60 },   /* 6 PLACE_R 回中张开 */
    {    0,   30,  -60,   0,   0,   0 },   /* 7 预留   自己填 */
};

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

/* 每个关节最近一次真正写到 PCA9685 的 PWM，值没变就不发 I2C */
static int16_t    s_last_pwm[ARM_JOINTS];

/* 安全层状态 */
static uint32_t   s_refresh_ms = 0;
static uint32_t   s_health_ms  = 0;
static uint8_t    s_fail_run   = 0;
static uint8_t    s_oe_off     = 0;
static uint8_t    s_pad_lost   = 0;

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

/* 注意：夹爪 0° 现在 = 舵机中位（半开），不再是连续舵机的"停"。
 * 所以动作组里"回 HOME"那一步必须显式带上夹爪角度，否则夹住的东西会被
 * 半开路过的 0° 直接放掉。 */
static const ActionStep s_act_grab[] = {
    { {   0, -30,  50,  20,   0,  ARM_GRIP_LIMIT_DEG },  800 },   /* 先张开到位 */
    { {   0, -30,  50,  20,   0, -ARM_GRIP_LIMIT_DEG }, 1000 },   /* 闭合夹爪 */
    { {   0,  30, -60,   0,   0, -ARM_GRIP_LIMIT_DEG },  900 },   /* 回 HOME 但保持夹紧 */
};

static const ActionStep s_act_release[] = {
    { {   0, -30,  50,  20,   0, -ARM_GRIP_LIMIT_DEG },  800 },   /* 带着物体过去，先不松 */
    { {   0, -30,  50,  20,   0,  ARM_GRIP_LIMIT_DEG }, 1000 },   /* 张开夹爪 */
    { {   0,  30, -60,   0,   0,  ARM_GRIP_LIMIT_DEG },  900 },   /* 收回时保持张开 */
};

static const ActionStep s_act_home[] = {
    { {   0,  30, -60,   0,   0,   0 }, 1000 },
};

/* ================== 手柄按键触发的动作组（数据自己填） ==================
 * 一个动作组 = 若干"动作"，每个动作 = 6 个目标角度 + 过渡时间 ms。
 * 列顺序和 s_pose 完全一样：base、sh、el、wp、wr、grip。
 *   - 夹爪列：-60 全夹 / 0 半开（中位，不是"停"）/ +60 全开。
 *   - 过渡时间宁大勿小：大了只是到位后原地等，不影响角度；
 *     给小了会这一步还没走完就被下一步打断，看着一顿一顿的。
 *   - 没填过的表里是 HOME 姿态的占位数据，直接烧录也不会乱甩机械臂。
 *     把自己要的角度写进标了 TODO 的那几行即可。
 *   - 增删行不用改别的地方：每组的"动作个数"是用 sizeof 现算的，
 *     想加第 4 个动作就再拷一行。
 */
static const ActionStep s_act_lb[] = {          /* LB：4 个动作 */
    { {  -10,   -7,  -34,  30,  -31,  -60 }, 400 },
    { {  -10,   -7,  -34,  43,  -31,  -60 }, 500 },
    { {  -10,   25,  -66,  49,  -25,  -60 }, 500 },
    { {    0,   50,  -66,  40,    0,  -60 }, 400 },
};

static const ActionStep s_act_rb[] = {          /* RB：4 个动作 */
    { {   0,  13, -40,  39,  43, -60 }, 400 },
    { {   0,  13, -40,  64,  43, -60 }, 500 },
    { {  -3,  30, -66,  57,  43, -60 }, 500 },
    { {   0,  50, -66,  40,   0, -60 }, 400 },
};

static const ActionStep s_act_x[] = {           /* X：2 个动作 */
    { {  -3, -90, 31, 40, 0, 0 }, 1500 },
    { {  -3, -90, 31, 40, 0, 0 }, 1000 },
};

static const ActionStep s_act_dpad_l[] = {      /* 十字键 ← */
    { {    0, -27, -28, -20, 0, 30 }, 1300 },
};

static const ActionStep s_act_dpad_r[] = {      /* 十字键 → */
    { {   0, -27, -28, -20,  0,  -60  }, 700 },
    { {   0,  50, -66,  40,  0,  -60  }, 1000 },
};

typedef struct {
    const ActionStep *steps;
    uint8_t           count;
} ActionDef;

static const ActionDef s_actions[ARM_ACTION_COUNT] = {
    { s_act_grab,    (uint8_t)(sizeof(s_act_grab)    / sizeof(s_act_grab[0]))    },
    { s_act_release, (uint8_t)(sizeof(s_act_release) / sizeof(s_act_release[0])) },
    { s_act_home,    (uint8_t)(sizeof(s_act_home)    / sizeof(s_act_home[0]))    },
    { s_act_lb,      (uint8_t)(sizeof(s_act_lb)      / sizeof(s_act_lb[0]))      },
    { s_act_rb,      (uint8_t)(sizeof(s_act_rb)      / sizeof(s_act_rb[0]))      },
    { s_act_x,       (uint8_t)(sizeof(s_act_x)       / sizeof(s_act_x[0]))       },
    { s_act_dpad_l,  (uint8_t)(sizeof(s_act_dpad_l)  / sizeof(s_act_dpad_l[0]))  },
    { s_act_dpad_r,  (uint8_t)(sizeof(s_act_dpad_r)  / sizeof(s_act_dpad_r[0]))  },
};

/* 串口日志用：名字要和上面的 s_actions 顺序一一对应 */
static const char *const s_action_name[ARM_ACTION_COUNT] = {
    "GRAB", "RELEASE", "HOME", "LB", "RB", "X", "DPAD_L", "DPAD_R"
};

static const ActionDef *s_playing   = 0;
static uint8_t          s_play_id   = 0;
static uint8_t          s_play_step = 0;
static uint16_t         s_play_elapsed = 0;

/* ================== 内部辅助 ================== */

static int16_t clamp_i16(int16_t v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static int16_t Arm_DegToPwm(uint8_t idx, int16_t val)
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

    return clamp_i16((int16_t)pwm, (int16_t)c->min_pwm, (int16_t)c->max_pwm);
}

/* Arm_DegToPwm 的逆运算：把板子上读回来的脉宽反算成角度。
 * 复位后靠它把机械臂"捡"回原来的位置。 */
static int16_t Arm_PwmToDeg(uint8_t idx, uint16_t pwm)
{
    const JointCfg *c = &s_joint[idx];
    int32_t span = (int32_t)c->max_pwm - (int32_t)c->min_pwm;
    int32_t mid  = (int32_t)c->min_pwm + span / 2;
    int32_t deg  = (((int32_t)pwm - mid) * 180) / span;

    if (c->invert) deg = -deg;
    return clamp_i16((int16_t)deg, c->deg_min, c->deg_max);
}

static void Arm_WriteJoint(uint8_t idx, int16_t val)
{
    int16_t pwm = Arm_DegToPwm(idx, val);

    /* 值没变就不发 I2C：摇杆每帧都在写同一个角度时不再刷总线。
     * continuous=1 的通道（目前没有）每次都写，保证 stop 一定落到板上。
     *
     * 注意：正因为"没变不发"，一旦这个通道被写歪，它就会一直挂着不动，
     * 所以 Arm_Tick 里还有每 ARM_REFRESH_MS 一次的全量重写兜底。 */
    if (!s_joint[idx].continuous && pwm == s_last_pwm[idx]) return;
    s_last_pwm[idx] = pwm;

    if (PCA9685_SetPWM(s_joint[idx].channel, 0, (uint16_t)pwm) != HAL_OK) {
        /* 校验写连"写下去 != 读回来"也算失败，走到这里说明总线真的有问题：
         * 1) 连续失败到 ARM_FAIL_LIMIT 次就拉高 SERVO_OE，宁可让舵机没信号，
         *    也不让板子继续输出错误波形把它带飞；
         * 2) 顺手救一次总线（200ms 节流，避免把主循环拖死）。 */
        s_last_pwm[idx] = -1;        /* 强制下一帧重写 */

        if (s_fail_run < 0xFFU) s_fail_run++;
        if (s_fail_run >= ARM_FAIL_LIMIT && !s_oe_off) {
            s_oe_off = 1;
            HAL_GPIO_WritePin(SERVO_OE_GPIO_Port, SERVO_OE_Pin, GPIO_PIN_SET);
            Bsp_Printf("[ARM] I2C1 连续失败 %u 次，已拉高 SERVO_OE 切断舵机脉冲\r\n",
                       (unsigned)s_fail_run);
        }

        static uint32_t s_recover_ms = 0;
        uint32_t now = Bsp_GetMs();
        if (now - s_recover_ms > 200U) {
            s_recover_ms = now;
            Bsp_I2c_BusRecover(BSP_I2C1);
        }
    } else {
        s_fail_run = 0;
        if (s_oe_off) {              /* 总线自己活过来了：重新使能输出 */
            s_oe_off = 0;
            HAL_GPIO_WritePin(SERVO_OE_GPIO_Port, SERVO_OE_Pin, GPIO_PIN_RESET);
            Bsp_Printf("[ARM] I2C1 恢复，重新使能舵机输出\r\n");
        }
    }
}

/* 无条件把所有关节的当前值重写一遍（打掉缓存）。
 * 被写歪 / 板子复位 / 半截写入造成的坏状态，最多只活一个刷新周期。 */
static void Arm_RefreshAll(void)
{
    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
        s_last_pwm[i] = -1;
        Arm_WriteJoint(i, s_js[i].cur);
    }
}

/* 启动一个关节的过渡。定位关节（含夹爪）走 ms 线性插值，
 * 角度先按 deg_min/deg_max 钳位，所以姿态表里写超了也顶不出限位。 */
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

/* 把关节立刻设到 deg（无过渡）。
 * 注意：不改 s_target_cd —— 0.01° 的余数由 Arm_RateStep 保管，
 * 这里若回写 deg*100 会把余数截掉，导致每帧积分 <1° 时永远走不动。 */
static void Arm_SetJointImmediate(uint8_t idx, int16_t deg)
{
    deg = clamp_i16(deg, s_joint[idx].deg_min, s_joint[idx].deg_max);

    JointState *st = &s_js[idx];
    st->cur        = deg;
    st->from       = deg;
    st->to         = deg;
    st->active     = 0;
    st->elapsed_ms = 0;
    st->total_ms   = 0;
    Arm_WriteJoint(idx, deg);
}

static void Arm_PrintPose(const char *tag, uint8_t id)
{
    const int16_t *q = s_pose[id];
    Bsp_Printf("[ARM] %s[%u] base:%d sh:%d el:%d wp:%d wr:%d grip:%d\r\n",
               tag, (unsigned)id, q[0], q[1], q[2], q[3], q[4], q[5]);
}

/* ================== 对外接口 ================== */

/* 热启动：MCU 复位时舵机板并没有断电，它的 LED 寄存器里就是复位前的
 * 最后一条命令。把脉宽读回来反算成角度、原地恢复，机械臂就不会在每次
 * 按复位键时"啪"地甩回 HOME —— 底座那个满速大行程甩动最危险，
 * 而且如果 HOME 在物理上不可达，舵机就会一直顶着不放。
 * 返回 1 = 成功恢复；0 = 板子也被复位过 / 没配好，需要冷启动。 */
static uint8_t Arm_TryRestoreFromBoard(void)
{
    int16_t tmp[ARM_JOINTS];

    if (!PCA9685_HealthCheck()) return 0;

    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
        uint16_t pwm = 0U;

        if (!PCA9685_GetPWM(s_joint[i].channel, &pwm)) return 0;

        if (s_joint[i].continuous) {     /* 连续舵机没法恢复"速度"，一律先停 */
            tmp[i] = 0;
            continue;
        }

        /* 0 = 上电后从没写过；越界 = 板子被复位过 / 寄存器被写歪 → 不能信 */
        if (pwm < s_joint[i].min_pwm || pwm > s_joint[i].max_pwm) return 0;

        tmp[i] = Arm_PwmToDeg(i, pwm);
    }

    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
        s_js[i].cur        = tmp[i];
        s_js[i].from       = tmp[i];
        s_js[i].to         = tmp[i];
        s_js[i].active     = 0;
        s_js[i].elapsed_ms = 0;
        s_js[i].total_ms   = 0;
        s_last_pwm[i]      = -1;
        if (s_joint[i].continuous) Arm_WriteJoint(i, 0);   /* 夹爪先停住 */
    }

    Arm_SyncTargetCache();
    return 1;
}

void Arm_Init(void)
{
    uint8_t ok       = 0;
    uint8_t restored = Arm_TryRestoreFromBoard();

    if (restored) {
        ok = 1;
        Bsp_Printf("[ARM] 热启动：从舵机板读回上次位置，原地保持，不动机械臂\r\n");
    }

    /* 冷启动：整板重来。按复位键的瞬间总线可能正好停在一个半截事务上，
     * 所以失败要能重试（先甩 9 个时钟把从机捅出来），而不是直接放弃。 */
    for (uint8_t t = 0; t < 3U && !ok; t++) {
        if (PCA9685_Init(ARM_I2C_HANDLE) == HAL_OK && PCA9685_HealthCheck()) {
            ok = 1;
        } else {
            Bsp_I2c_BusRecover(BSP_I2C1);
        }
    }

    if (!ok) {
        /* 板子状态未知：宁可让舵机没信号，也不要把未知波形送给它。
         * s_initialized 保持 0，App 那边调 Arm_EnableOutputs() 也不会打开 OE。 */
        HAL_GPIO_WritePin(SERVO_OE_GPIO_Port, SERVO_OE_Pin, GPIO_PIN_SET);
        Bsp_Printf("[ARM] PCA9685 初始化失败，保持输出关闭 (i2c err=%u)\r\n",
                   (unsigned)Bsp_I2c_ErrorCount(BSP_I2C1));
        return;
    }

    if (!restored) {
        for (uint8_t i = 0; i < ARM_JOINTS; i++) {
            s_js[i].cur        = s_home[i];
            s_js[i].from       = s_home[i];
            s_js[i].to         = s_home[i];
            s_js[i].active     = 0;
            s_js[i].elapsed_ms = 0;
            s_js[i].total_ms   = 0;
            s_last_pwm[i]      = -1;
            Arm_WriteJoint(i, s_home[i]);
        }
        Arm_SyncTargetCache();
    }

    s_playing      = 0;
    s_play_step    = 0;
    s_play_elapsed = 0;
    s_last_ms      = Bsp_GetMs();
    s_pad_last_ms  = Bsp_GetMs();
    s_last_buttons = 0;
    s_refresh_ms   = Bsp_GetMs();
    s_health_ms    = Bsp_GetMs();
    s_fail_run     = 0;
    s_oe_off       = 0;
    s_pad_lost     = 1;              /* 手柄没开口之前一律当掉线 */
    for (uint8_t i = 0; i < ARM_JOINTS; i++) s_rate_acc[i] = 0;

    s_initialized  = 1;

    Bsp_Printf("[ARM] 初始化完毕\r\n");
}

/* 只有初始化成功才允许打开舵机输出。
 * 之前 app_main 里那行裸的 HAL_GPIO_WritePin(PB5, RESET) 不管初始化成败，
 * 都会把未知状态直接送给舵机。 */
void Arm_EnableOutputs(void)
{
    if (!s_initialized) return;

    s_oe_off = 0;
    HAL_GPIO_WritePin(SERVO_OE_GPIO_Port, SERVO_OE_Pin, GPIO_PIN_RESET);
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

const int16_t *Arm_GetPose(uint8_t id)
{
    if (id >= ARM_POSE_COUNT) return 0;
    return s_pose[id];
}

void Arm_GotoPose(uint8_t id, uint16_t ms)
{
    const int16_t *q = Arm_GetPose(id);
    if (q == 0) return;
    Arm_PrintPose("goto", id);
    Arm_MoveTo(q, ms);
}

void Arm_PlayAction(uint8_t action_id)
{
    if (!s_initialized) return;
    if (action_id >= ARM_ACTION_COUNT) return;

    s_playing      = &s_actions[action_id];
    s_play_id      = action_id;
    s_play_step    = 0;
    s_play_elapsed = 0;

    Bsp_Printf("[ARM] 动作组 %s 开始（%u 个动作）\r\n",
               s_action_name[action_id], (unsigned)s_playing->count);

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

    /* 定位关节（含夹爪）原地保持：夹爪会保持住当前的夹紧力，
     * 不会像连续舵机那样"停脉冲"。想松开请用姿态 / LT。 */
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

    /* --- 兜底 1：定时全量重写，不依赖"值是否变化" ---
     * 已经断过脉冲（总线判死）时降到 1s 一次：此时每次写都要付 20ms 超时，
     * 6 个关节轮一遍就是 120ms，不能每 100ms 来一次。
     * 但也不能不做——这是总线恢复后自动复活的唯一途径。 */
    uint32_t refresh_ms = s_oe_off ? (ARM_REFRESH_MS * 10U) : ARM_REFRESH_MS;
    if ((uint32_t)(now - s_refresh_ms) >= refresh_ms) {
        s_refresh_ms = now;
        Arm_RefreshAll();
    }

    /* --- 兜底 2：定时检查舵机板还活着（睡眠位 / 自增位 / 频率） ---
     * 总线已判死时跳过：PCA9685_Init 要写 20 多次，会把主循环拖到几百 ms。 */
    if (!s_oe_off && (uint32_t)(now - s_health_ms) >= ARM_HEALTH_MS) {
        s_health_ms = now;
        if (!PCA9685_HealthCheck()) {
            Bsp_Printf("[ARM] PCA9685 状态异常(睡眠/自增丢失/频率不对)，整板重新初始化\r\n");
            (void)PCA9685_Init(ARM_I2C_HANDLE);
            Arm_RefreshAll();
        }
    }

    /* --- 兜底 3：每 5s 打一次 I2C 统计 ---
     * verify 涨 = "HAL 说写成功，但读回来不是那个值"，即 I2C 静默错位。
     * 这是判断"到底是不是总线在说谎"的唯一硬指标。 */
    static uint32_t s_stats_ms = 0;
    if ((uint32_t)(now - s_stats_ms) >= 5000U) {
        s_stats_ms = now;
        const BspI2cStats *st = Bsp_I2c_GetStats(BSP_I2C1);
        /* oe:1 = 已经因为 I2C 连续失败切断舵机脉冲（所有关节都会失去保持力，
         *        夹爪表现为"堵着一会儿突然松掉"），grip 是当前下发的夹爪角度。 */
        Bsp_Printf("[ARM] i2c1 ok:%lu fail:%lu verify:%lu recover:%lu oe:%u grip:%d\r\n",
                   (unsigned long)st->ok, (unsigned long)st->fail,
                   (unsigned long)st->verify_fail, (unsigned long)st->recover,
                   (unsigned)s_oe_off, Arm_GetJoint(J_GRIPPER));
    }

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
                Bsp_Printf("[ARM] 动作组 %s 结束\r\n", s_action_name[s_play_id]);
                s_playing = 0;
            } else {
                const ActionStep *s = &s_playing->steps[s_play_step];
                Bsp_Printf("[ARM] 动作组 %s 第 %u/%u 个动作\r\n",
                           s_action_name[s_play_id],
                           (unsigned)(s_play_step + 1), (unsigned)s_playing->count);
                for (uint8_t i = 0; i < ARM_JOINTS; i++) {
                    Arm_StartJoint(i, s->pose[i], s->ms);
                }
            }
        }
    }
}

/* ================== 手柄映射 ================== */
/* 正常模式（MODE_ARM）
 *   左摇杆 X       -> J_BASE     ch0 底座回转
 *   左摇杆 Y       -> J_ELBOW    ch2 小臂俯仰
 *   十字键 ↑ / ↓   -> J_SHOULDER ch6 大臂升降
 *   十字键 ← / →   -> 播放动作组 ARM_ACTION_DPAD_L / ARM_ACTION_DPAD_R（表在下面自己填）
 *   右摇杆 X / Y   -> J_WRIST_R / J_WRIST_P  ch4 腕回转 / ch3 腕俯仰
 *   LT / RT        -> J_GRIPPER 位置控制（深度=张开/闭合角速度，松开就停住）
 *   LB             -> 播放动作组 ARM_ACTION_LB（表在下面自己填）
 *   RB             -> 播放动作组 ARM_ACTION_RB（表在下面自己填）
 *   X              -> 播放动作组 ARM_ACTION_X （表在下面自己填）
 *   A / B          -> 走到姿态 ARM_POSE_BTN_A / ARM_POSE_BTN_B（见 arm.h）
 *   Y              -> 回 HOME（姿态 0）
 *   RS（右摇杆按下）-> 急停（冻结所有关节）
 */

#define PAD_STICK_DEADZONE   4000      /* 摇杆死区（轴范围 ±32768），老手柄漂移常 3000+ */
#define PAD_STICK_RATE       60        /* 满偏速度 deg/s */
#define PAD_BASE_RATE        30        /* 底座用左摇杆 X，慢一点 */
#define PAD_ELBOW_RATE       45
#define PAD_SHOULDER_RATE    40        /* 大臂按住旋转速度 deg/s */
#define PAD_GRIP_DEADZONE    20        /* 扳机死区，0~255 */
#define PAD_GRIP_RATE        100        /* 扳机满偏 -> 夹爪角速度 60°/s，±60° 走完约 2s */

/* 死区外线性映射：死区边缘 0，满偏 PAD_STICK_RATE */
static int16_t Pad_AxisToRate(int16_t axis, int16_t rate_max)
{
    int32_t a = axis;
    int32_t dz = PAD_STICK_DEADZONE;
    int32_t span = 32768 - dz;

    if (a > -dz && a < dz) return 0;
    if (a > 0) a = a - dz;
    else       a = a + dz;

    return (int16_t)(a * rate_max / span);
}

/* 速度积分到 0.01° 目标，再写关节 */
static void Arm_RateStep(uint8_t idx, int16_t rate, uint32_t dt)
{
    if (rate == 0) {
        s_rate_acc[idx] = 0;
        return;
    }

    int32_t inc      = s_rate_acc[idx] + (int32_t)rate * (int32_t)dt;
    int32_t delta_cd = inc / 10;
    s_rate_acc[idx]  = inc - delta_cd * 10;
    if (delta_cd == 0) return;

    int32_t lo = (int32_t)s_joint[idx].deg_min * 100;
    int32_t hi = (int32_t)s_joint[idx].deg_max * 100;

    int32_t next = s_target_cd[idx] + delta_cd;
    if (next < lo) next = lo;
    if (next > hi) next = hi;

    if (next == s_target_cd[idx]) return;
    s_target_cd[idx] = next;

    Arm_SetJointImmediate(idx, (int16_t)(next / 100));
}

/* 夹爪：180° 定位舵机，扳机深度 = 角速度。
 * 和连续旋转舵机不一样，这里不能"直接写速度指令"，而是把扳机积分成
 * 目标角度（0.01°），再交给 Arm_RateStep 限幅到 ±ARM_GRIP_LIMIT_DEG 后写脉宽。
 * 松开扳机 -> 角速度 0 -> 目标角度保持 -> 夹爪停在原地（不会自己溜）。 */
static void Arm_GripperStep(const Padstate *pad, uint32_t dt)
{
    int16_t rate = 0;

    if (pad->rt > PAD_GRIP_DEADZONE) {
        rate = (int16_t)((int32_t)pad->rt * PAD_GRIP_RATE / 255);
        rate = (int16_t)(-rate);                       /* RT: 闭合（角度往负走） */
    } else if (pad->lt > PAD_GRIP_DEADZONE) {
        rate = (int16_t)((int32_t)pad->lt * PAD_GRIP_RATE / 255);  /* LT: 张开（往正走） */
    }

    if (rate == 0) {
        s_rate_acc[(uint8_t)J_GRIPPER] = 0;            /* 松开就停，不留积分余量 */
        return;
    }

    /* 撞到 ±60° 限位后 Arm_RateStep 会自己钳住目标，不会再往外写，
     * 这里只管按速度积分。 */
    Arm_RateStep((uint8_t)J_GRIPPER, rate, dt);
}

void Arm_ApplyPad(const Padstate *pad)
{
    if (!s_initialized || pad == 0) return;

    /* 手柄掉线后绝不能拿最后一帧陈旧数据继续积分：
     * app_mode 只在掉线那一刻停一次，而这里是每 10ms 都会被调用一次，
     * 底座会顺着最后按住的十字键一路顶到底。 */
    if (!Pad_IsAlive()) {
        if (!s_pad_lost) {
            s_pad_lost = 1;
            Arm_Stop();
        }
        return;
    }
    s_pad_lost = 0;

    uint32_t btn   = pad->buttons;
    uint32_t rise  = btn & ~s_last_buttons;
    s_last_buttons = btn;

    if (rise & PAD_RS) { Arm_Stop(); return; }                      /* 急停（原 X 键） */
    if (rise & PAD_LB) { Arm_PlayAction(ARM_ACTION_LB); return; }   /* LB */
    if (rise & PAD_RB) { Arm_PlayAction(ARM_ACTION_RB); return; }   /* RB */
    if (rise & PAD_X)  { Arm_PlayAction(ARM_ACTION_X);  return; }   /* X  */
    if (rise & PAD_DPAD_LEFT)  { Arm_PlayAction(ARM_ACTION_DPAD_L); return; }   /* 十字键 ← */
    if (rise & PAD_DPAD_RIGHT) { Arm_PlayAction(ARM_ACTION_DPAD_R); return; }   /* 十字键 → */
    if (rise & PAD_A) { Arm_GotoPose(ARM_POSE_BTN_A, ARM_POSE_MOVE_MS); return; }
    if (rise & PAD_B) { Arm_GotoPose(ARM_POSE_BTN_B, ARM_POSE_MOVE_MS); return; }
    if (rise & PAD_Y) { Arm_GotoPose(0, ARM_POSE_MOVE_MS); return; }   /* HOME = 姿态 0 */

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

    /* ---------- 左摇杆 X：底座（ch0） ---------- */
    Arm_RateStep((uint8_t)J_BASE, Pad_AxisToRate(pad->lx, PAD_BASE_RATE), dt);

    /* ---------- 左摇杆 Y：小臂（ch2） ---------- */
    Arm_RateStep((uint8_t)J_ELBOW, Pad_AxisToRate(pad->ly, PAD_ELBOW_RATE), dt);

    /* ---------- 右摇杆 X / Y：腕回转（ch4）/ 腕俯仰（ch3） ---------- */
    Arm_RateStep((uint8_t)J_WRIST_R, Pad_AxisToRate(pad->rx, PAD_STICK_RATE), dt);
    Arm_RateStep((uint8_t)J_WRIST_P, Pad_AxisToRate(pad->ry, PAD_STICK_RATE), dt);

    /* ---------- 十字键 ↑ ↓：大臂（ch6）
     * ← → 已经让给动作组了（在上面上升沿那里），这里只留上下。 */
    {
        int16_t sh_rate = 0;

        if (btn & PAD_DPAD_UP)   sh_rate = +PAD_SHOULDER_RATE;
        if (btn & PAD_DPAD_DOWN) sh_rate = -PAD_SHOULDER_RATE;

        Arm_RateStep((uint8_t)J_SHOULDER, sh_rate, dt);
    }

    /* ---------- 夹爪 ---------- */
    Arm_GripperStep(pad, dt);
}
