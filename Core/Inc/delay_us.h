#ifndef __DELAY_US_H
#define __DELAY_US_H

#include "main.h"

/* 用 DWT 或简单空循环实现微秒暂停 */
static inline void OLED_DelayUs(uint32_t us)
{
    uint32_t cycles = us * (SystemCoreClock / 1000000U / 4U);
    while (cycles--)
    {
        __NOP();
    }
}

#endif /* __DELAY_US_H */
