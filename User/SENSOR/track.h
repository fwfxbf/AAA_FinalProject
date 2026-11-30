#ifndef __TRACK_H
#define __TRACK_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    TRACK_NORMAL = 0,
    TRACK_JUNCTION,
    TRACK_TURNING,
    TRACK_LOST,
    TRACK_STOP
} TrackState;

void       Track_Init(void);
void       Track_Task(void);
int16_t    Track_GetError(void);  /* 左边感测为负，右边感测为正 */
bool       Track_IsOnLine(void);
uint8_t    Track_GetRaw(void);
TrackState Track_GetState(void);

/* TRACK_STOP 时为 true，外部看到它应该立刻 Chassis_Stop() */
bool       Track_NeedStop(void);

#endif
