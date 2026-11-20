#include "ultrasonic_distance.h"
#include "delay_us.h"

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
    DelayUs(80);

    __HAL_TIM_CLEAR_FLAG(&Echo_USD, TIM_FLAG_UPDATE);
    __HAL_TIM_SET_COUNTER(&Echo_USD, 0);
    HAL_GPIO_WritePin(USDL_Trig_GPIO_Port, USDL_Trig_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(USDR_Trig_GPIO_Port, USDR_Trig_Pin, GPIO_PIN_RESET);
}

void USD_L(float *distance)
{
    *distance = -1.0f;
    distanceL = distance;
    HAL_GPIO_WritePin(USDL_Trig_GPIO_Port, USDL_Trig_Pin, GPIO_PIN_SET);
}

void USD_R(float *distance)
{
    *distance = -1.0f;
    distanceR = distance;
    HAL_GPIO_WritePin(USDR_Trig_GPIO_Port, USDR_Trig_Pin, GPIO_PIN_SET);
}

void USD_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    static uint16_t L_rise, L_fall, R_rise, R_fall;
    if (htim->Instance == Echo_USD.Instance)
    {
        if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
        {
            L_rise = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
        }
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
        {
            L_fall = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
            if (distanceL != NULL)
            {
                // 16位计数器回绕由无符号减法自动处理
                *distanceL = (float)(uint16_t)(L_fall - L_rise) * USD_SPEED / 20000.0f;
                distanceL = NULL; // 本次测量结束，避免后续回波写入已失效的变量
            }
        }
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3)
        {
            R_rise = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
        }
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4)
        {
            R_fall = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_4);
            if (distanceR != NULL)
            {
                *distanceR = (float)(uint16_t)(R_fall - R_rise) * USD_SPEED / 20000.0f;
                distanceR = NULL;
            }
        }
    }
}
