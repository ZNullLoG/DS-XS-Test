#ifndef __BKP_DATA_H
#define __BKP_DATA_H

#include "stm32f4xx_hal.h"

#define BKPSRAM_BASE 0x40024000UL
#define BKP_OK_VALUE 0x9a114514UL

typedef struct
{
    uint32_t ok;
    uint16_t motor_pwm_L[128];
    float motor_speed_L[128];
    uint16_t motor_pwm_R[128];
    float motor_speed_R[128];
} BackupData_t;

// 初始化片内备份区
// VBAT 供电
void BKPSRAM_Init(BackupData_t *array);

// 保存
void BKPSRAM_Save(void);

// 读取
// return 0: 成功 1: 失败
uint8_t BKPSRAM_Load(void);

#endif /* __BKP_DATA_H */
