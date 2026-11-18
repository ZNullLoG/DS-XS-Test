#include "main.h"

void DelayUs(uint32_t us)
{
    uint32_t cycles = us * (SystemCoreClock / 1000000U / 4U);
    while (cycles--)
    {
        __NOP();
    }
}
