#include "track.h"
#include "bsp_i2c.h"
#include "bsp_time.h"

//传感器参数
#define TRACK_ADDR   0x12U
#define TRACK_REG    0x30U

/* 模块极性：1 = 压线输出 0（需要取反），0 = 压线输出 1（不用取反） */
#define TRACK_ACTIVE_LOW   1

//阈值
#define WIDTH_LINE          3U     //正常线宽：1~3 个探头
#define WIDTH_SIDE          5U     //单侧横线：4~5 个探头（正常线最多 2~3 个）
#define WIDTH_JUNCTION      7U     //全黑/十字：7~8 个探头（原 9U 永远达不到）
#define JUNC_CONFIRM        3U     //连续 3 拍才认路口
#define JUNC_DIR_THRESHOLD  10     //黑区中心偏离超过这个值，就按黑区方向转
#define TURN_MIN_MS         250U   //转弯至少转这么久（防止刚进来就退出）
#define TURN_TIMEOUT_MS     3000U  //转弯最多转这么久（保险丝，防止一直打转）
#define CENTER_OK           50     //线中心偏离小于这个值就算"回到中间了"
#define LOST_TIMEOUT_MS     2000U  // 丢线超过 2000ms 停车
#define I2C_FAIL_MAX        5U     // I2C 连续失败 5 次就当丢线

/* X1 最左 → X8 最右 */
static const int16_t W[8] = { -100, -71, -43, -14, 14, 43, 71, 100 };

//预设路线
typedef enum { ACT_STRAIGHT = 0, ACT_LEFT, ACT_RIGHT } Act;

static const Act PLAN[] = { ACT_STRAIGHT, ACT_RIGHT, ACT_LEFT };
#define PLAN_NUM  (sizeof(PLAN) / sizeof(PLAN[0]))

//内部状态
static uint8_t    s_raw;
static bool       s_wait;
static int16_t    s_err;
static TrackState s_state;
static uint8_t    s_junc_cnt;
static uint32_t   s_state_ms;
static int8_t     s_last_dir;
static uint8_t    s_plan_idx;
static uint8_t    s_fail;       // I2C 连续失败次数
static bool       s_armed;      // 已经看到过正常线，才允许识别下一个路口

//采样（非阻塞，一拍一次：先取上一次的数据，再发起下一次请求）
static void Track_Sample(void)
{
    uint8_t reg = TRACK_REG;
    uint8_t d;

    /* ① 取回 10ms 前请求的数据 */
    if (s_wait) {
        if (Bsp_I2c_Read(BSP_I2C2, TRACK_ADDR, &d, 1)) {
#if TRACK_ACTIVE_LOW
            s_raw  = (uint8_t)(~d);
#else
            s_raw  = d;
#endif
            s_fail = 0;
        } else if (++s_fail >= I2C_FAIL_MAX) {
            s_raw  = 0;                 // 通信挂了，当作丢线
            s_fail = I2C_FAIL_MAX;
        }
    }

    /* ② 立刻发起下一次请求，10ms 后的下一拍来取 */
    if (Bsp_I2c_Write(BSP_I2C2, TRACK_ADDR, &reg, 1)) {
        s_wait = true;
    } else {
        s_wait = false;
        if (++s_fail >= I2C_FAIL_MAX) {
            s_raw  = 0;
            s_fail = I2C_FAIL_MAX;
        }
    }
}

/* 特征：连续黑的最大宽度 + 中心 */
static void Line_Feature(uint8_t raw, uint8_t *width, int16_t *center)
{
    uint8_t best   = 0;
    uint8_t run    = 0;
    int     start  = 0;
    int     bstart = 0;
    int     i;

    for (i = 0; i < 8; i++) {
        if (raw & (1u << (7 - i))) {
            if (run == 0) {
                start = i;
            }
            run++;
            if (run > best) {
                best   = run;
                bstart = start;
            }
        } else {
            run = 0;
        }
    }

    *width = best;
    if (best == 0) {
        *center = 0;
    } else {
        *center = (int16_t)((W[bstart] + W[bstart + best - 1]) / 2);
    }
}

/* 加权平均误差 */
static int16_t Line_WeightedError(uint8_t raw)
{
    int32_t sum = 0;
    int     n   = 0;
    int     i;

    for (i = 0; i < 8; i++) {
        if (raw & (1u << (7 - i))) {
            sum += W[i];
            n++;
        }
    }
    return (n > 0) ? (int16_t)(sum / n) : 0;
}

/* 进路口：查路线表；需要转向时，优先按黑区中心方向转 */
static void Enter_Junction(uint8_t width, int16_t center)
{
    Act act = PLAN[s_plan_idx];

    (void)width;

    s_plan_idx++;
    if (s_plan_idx >= PLAN_NUM) {
        s_plan_idx = 0;
    }

    s_junc_cnt = 0;
    s_armed    = false;
    s_state_ms = Bsp_GetMs();

    /* 先按黑区方向：单侧 6 个时 center=±28，一定走这里 */
    if (center < -JUNC_DIR_THRESHOLD) {
        s_last_dir = -1;        /* 黑区偏左 → 左转 */
    } else if (center > JUNC_DIR_THRESHOLD) {
        s_last_dir = 1;         /* 黑区偏右 → 右转 */
    } else if (act == ACT_STRAIGHT) {
        /* 只有黑区居中（全黑十字）时，才看 PLAN 的直行 */
        s_state = TRACK_JUNCTION;
        s_err   = 0;
        return;
    } else {
        /* 居中但 PLAN 是转向：用 PLAN 兜底 */
        s_last_dir = (act == ACT_LEFT) ? -1 : 1;
    }

    s_state = TRACK_TURNING;
    s_err   = (int16_t)(s_last_dir * 100);
}

/* 初始化 */
void Track_Init(void)
{
    Bsp_I2c_Init(BSP_I2C2);

    s_raw      = 0;
    s_wait     = false;
    s_err      = 0;
    s_state    = TRACK_NORMAL;
    s_junc_cnt = 0;
    s_state_ms = Bsp_GetMs();
    s_last_dir = 1;
    s_plan_idx = 0;
    s_fail     = 0;
    s_armed    = true;
}

/* 10ms 任务：采样 + 状态机 */
void Track_Task(void)
{
    uint8_t width;
    int16_t center;

    Track_Sample();
    Line_Feature(s_raw, &width, &center);

    switch (s_state)
    {
    /* 正常循迹 */
    case TRACK_NORMAL:
        if (width == 0) {
            s_err      = (int16_t)(s_last_dir * 100);
            s_state    = TRACK_LOST;
            s_state_ms = Bsp_GetMs();
            break;
        }

        if (width <= WIDTH_LINE) {
            s_armed = true;     // 已经是正常线宽，可以识别下一个路口了
        }

        if (s_armed &&
            ((width >= WIDTH_JUNCTION) ||
             ((width >= WIDTH_SIDE) && (center != 0)))) {
            if (++s_junc_cnt >= JUNC_CONFIRM) {
                Enter_Junction(width, center);
            }
            break;
        }

        s_junc_cnt = 0;
        s_err      = Line_WeightedError(s_raw);
        s_last_dir = (s_err >= 0) ? 1 : -1;
        break;

    /* 路口：直行穿过（等黑区变窄） */
    case TRACK_JUNCTION:
        s_junc_cnt = 0;
        s_err      = 0;
        if (width <= WIDTH_LINE) {
            s_state    = TRACK_NORMAL;
            s_state_ms = Bsp_GetMs();
        }
        break;

    /* 路口：转弯（看到线回到中间就停，时间只做保护） */
    case TRACK_TURNING:
        s_junc_cnt = 0;
        s_err      = (int16_t)(s_last_dir * 100);

        if ((Bsp_GetMs() - s_state_ms) >= TURN_MIN_MS) {
            /* 线回到中间了 —— 转完了 */
            if ((width > 0) && (width <= WIDTH_LINE) &&
                (center > -CENTER_OK) && (center < CENTER_OK)) {
                s_state    = TRACK_NORMAL;
                s_state_ms = Bsp_GetMs();
            }
            /* 保险丝：转太久还没找到线，强制放弃 */
            else if ((Bsp_GetMs() - s_state_ms) >= TURN_TIMEOUT_MS) {
                s_state    = TRACK_NORMAL;
                s_state_ms = Bsp_GetMs();
            }
        }
        break;

    /* 丢线 */
    case TRACK_LOST:
        s_junc_cnt = 0;
        s_err      = (int16_t)(s_last_dir * 100);
        if (width != 0) {
            s_state    = TRACK_NORMAL;
            s_state_ms = Bsp_GetMs();
        } else if ((Bsp_GetMs() - s_state_ms) >= LOST_TIMEOUT_MS) {
            s_state = TRACK_STOP;
        }
        break;

    /* 停车（留出口：线回来了就恢复） */
    case TRACK_STOP:
    default:
        s_junc_cnt = 0;
        s_err      = 0;
        if (width != 0) {
            s_state    = TRACK_NORMAL;
            s_state_ms = Bsp_GetMs();
        }
        break;
    }
}

/* 对外读取 */
int16_t    Track_GetError(void)   { return s_err; }
uint8_t    Track_GetRaw(void)     { return s_raw; }
bool       Track_IsOnLine(void)   { return s_raw != 0; }
TrackState Track_GetState(void)   { return s_state; }
bool       Track_NeedStop(void)   { return s_state == TRACK_STOP; }