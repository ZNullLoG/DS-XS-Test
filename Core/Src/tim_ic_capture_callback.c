#include "main.h"
#include "ultrasonic_distance.h"

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    USD_TIM_IC_CaptureCallback(htim);
}
