#include "main.h"

void DelayUs(uint32_t us)
{
    // 循环变量必须为 volatile，否则 -O3 下整个空循环可能被优化掉
    volatile uint32_t cycles = us * (SystemCoreClock / 1000000U / 4U);

    while (cycles--)
    {
        __NOP();
    }
}
