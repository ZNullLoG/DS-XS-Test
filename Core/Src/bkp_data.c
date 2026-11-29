#include "bkp_data.h"

volatile uint8_t *bkp = (volatile uint8_t *)BKPSRAM_BASE;
static uint8_t *bkp_array;

void BKPSRAM_Init(BackupData_t *array)
{
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_BKPSRAM_CLK_ENABLE();
    HAL_PWREx_EnableBkUpReg();

    while (__HAL_PWR_GET_FLAG(PWR_FLAG_BRR) == RESET)
    {
    }

    bkp_array = (uint8_t *)array;
}

void BKPSRAM_Save(void)
{
    uint32_t i;
    const uint32_t val = BKP_OK_VALUE;
    const uint8_t *val_p = (const uint8_t *)&val;

    for (i = 0; i < 4; i++)
        bkp[i] = 0;

    for (i = 0; i < sizeof(BackupData_t); i++)
        bkp[i + 4] = bkp_array[i];

    for (i = 0; i < 4; i++)
        bkp[i] = val_p[i];
}

uint8_t BKPSRAM_Load(void)
{
    uint32_t i;
    uint32_t val = 0;
    uint8_t *val_p = (uint8_t *)&val;

    for (i = 0; i < 4; i++)
        val_p[i] = bkp[i];

    if (val != BKP_OK_VALUE) // 读取失败
        return 1;

    for (i = 0; i < sizeof(BackupData_t); i++)
        bkp_array[i] = bkp[i + 4];

    return 0;
}
