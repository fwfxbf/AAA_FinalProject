#include "line_pid.h"

void LinePid_Init(LinePid_t *p, float kp, float ki, float kd, float out_max)
{
    p->kp       = kp;
    p->ki       = ki;
    p->kd       = kd;
    p->out_max  = out_max;
    p->i_max    = out_max;
    p->i_term   = 0.0f;
    p->last_err = 0.0f;
    p->started  = 0;
}

void LinePid_Reset(LinePid_t *p)
{
    p->i_term   = 0.0f;
    p->last_err = 0.0f;
    p->started  = 0;
}

float LinePid_Update(LinePid_t *p, int16_t err, float dt_s)
{
    float d;
    float out;

    if (dt_s <= 0.0f) {
        dt_s = 0.01f;
    }

    /* I：偏差 × 时间，累加后限幅，防止积分饱和 */
    p->i_term += p->ki * (float)err * dt_s;
    if (p->i_term >  p->i_max) p->i_term =  p->i_max;
    if (p->i_term < -p->i_max) p->i_term = -p->i_max;

    /* D：第一拍不算，否则 (err-0)/dt 会产生尖峰 */
    if (!p->started) {
        d = 0.0f;
        p->started = 1;
    } else {
        d = ((float)err - p->last_err) / dt_s;
    }
    p->last_err = (float)err;

    out = p->kp * (float)err + p->i_term + p->kd * d;

    if (out >  p->out_max) out =  p->out_max;
    if (out < -p->out_max) out = -p->out_max;

    return out;
}
