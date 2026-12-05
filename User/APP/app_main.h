#ifndef APP_MAIN_H
#define APP_MAIN_H
#include <stdint.h>


void App_Loop(void);

void App_Init(void);

int16_t Fwfx(int16_t raw_data, int16_t in_min, int16_t in_max, int16_t out_min, int16_t out_max);


#endif