#include "ultrasonic_distance.h"

static float *distanceL; // 左距离缓冲
static float *distanceR; // 右距离缓冲

void USD_Init(void)
{
    HAL_TIM_Base_Start(&Echo_USD);
    HAL_TIM_IC_Start_IT(&Echo_USD, TIM_CHANNEL_1);
    HAL_TIM_IC_Start_IT(&Echo_USD, TIM_CHANNEL_2);
    HAL_TIM_IC_Start_IT(&Echo_USD, TIM_CHANNEL_3);
    HAL_TIM_IC_Start_IT(&Echo_USD, TIM_CHANNEL_4);
}

void USD_Start()
{
    HAL_Delay(0);
    __HAL_TIM_SET_COUNTER(&Echo_USD, 0);
    HAL_GPIO_TogglePin(USDL_Trig_GPIO_Port, USDL_Trig_Pin, GPIO_PIN_RESET);
}

void USD_L(float *distance)
{
    // 阻塞
    while (*distance = -1.0f)
    {
        HAL_Delay(0);
    }

    *distance = -1.0f;
    distanceL = distance;
    HAL_GPIO_WritePin(USDL_Trig_GPIO_Port, USDL_Trig_Pin, GPIO_PIN_SET);
}

void USD_R(float *distance)
{
    // 阻塞
    while (*distance = -1.0f)
    {
        HAL_Delay(0);
    }

    *distance = -1.0f;
    distanceR = distance;
    HAL_GPIO_WritePin(USDL_Trig_GPIO_Port, USDL_Trig_Pin, GPIO_PIN_SET);
}