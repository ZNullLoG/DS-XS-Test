#ifndef __DELAY_US_H
#define __DELAY_US_H

#include "main.h"

// 微秒暂停
// 建议 5us 以上
static inline void DelayUs(uint16_t us)
{
    uint32_t ticks = us * (SystemCoreClock / 1000000); // 168MHz 时 1us = 168 周期
    uint32_t start;

    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0) // 首次调用时使能，重复执行无副作用
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }

    start = DWT->CYCCNT;

    while ((DWT->CYCCNT - start) < ticks)
    {
    }
}

#endif /* __DELAY_US_H */
