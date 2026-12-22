#ifndef __CLOCK_CONFIG_H__
#define __CLOCK_CONFIG_H__

#include "n32g45x.h"

void Clock_Init(void);
uint32_t Clock_GetAPB1TimerFreq(void);
uint32_t Clock_GetAPB2TimerFreq(void);
uint32_t Clock_GetAPB1Freq(void);

#endif /* __CLOCK_CONFIG_H__ */
