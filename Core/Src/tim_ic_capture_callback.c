#include "main.h"
#include "motor.h"
#include "ultrasonic_distance.h"

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    USD_TIM_IC_CaptureCallback(htim);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    Motor_AutoSpeed(htim);
}
