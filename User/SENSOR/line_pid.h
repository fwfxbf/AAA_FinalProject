#ifndef __LINE_PID_H
#define __LINE_PID_H

#include <stdint.h>

typedef struct {
    float   kp;
    float   ki;
    float   kd;
    float   i_term;
    float   last_err;
    float   out_max;
    float   i_max;
    uint8_t started;    /* 第一拍标志：防止 D 项从 0 起跳产生尖峰 */
} LinePid_t;

void  LinePid_Init(LinePid_t *p, float kp, float ki, float kd, float out_max);
void  LinePid_Reset(LinePid_t *p);
float LinePid_Update(LinePid_t *p, int16_t err, float dt_s);

#endif
