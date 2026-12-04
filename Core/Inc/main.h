/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define I2C_OLED hi2c1
#define Echo_USD htim1
#define Encoder_ML htim4
#define PWM_Motor htim9
#define Encoder_MR htim2
#define Event_Motor_AutoSpeed htim6
#define Key1_Pin GPIO_PIN_3
#define Key1_GPIO_Port GPIOE
#define Key0_Pin GPIO_PIN_4
#define Key0_GPIO_Port GPIOE
#define MR_PWM_Pin GPIO_PIN_6
#define MR_PWM_GPIO_Port GPIOE
#define MR_Out1_Pin GPIO_PIN_0
#define MR_Out1_GPIO_Port GPIOC
#define ML_Out1_Pin GPIO_PIN_1
#define ML_Out1_GPIO_Port GPIOC
#define MR_Out2_Pin GPIO_PIN_2
#define MR_Out2_GPIO_Port GPIOC
#define ML_Out2_Pin GPIO_PIN_3
#define ML_Out2_GPIO_Port GPIOC
#define Key_WKUP_Pin GPIO_PIN_0
#define Key_WKUP_GPIO_Port GPIOA
#define MR_Encoder2_Pin GPIO_PIN_1
#define MR_Encoder2_GPIO_Port GPIOA
#define ML_PWM_Pin GPIO_PIN_2
#define ML_PWM_GPIO_Port GPIOA
#define MR_Encoder1_Pin GPIO_PIN_5
#define MR_Encoder1_GPIO_Port GPIOA
#define LED2_Pin GPIO_PIN_6
#define LED2_GPIO_Port GPIOA
#define LED3_Pin GPIO_PIN_7
#define LED3_GPIO_Port GPIOA
#define CR1_Pin GPIO_PIN_7
#define CR1_GPIO_Port GPIOE
#define CL1_Pin GPIO_PIN_8
#define CL1_GPIO_Port GPIOE
#define CR2_Pin GPIO_PIN_9
#define CR2_GPIO_Port GPIOE
#define CL2_Pin GPIO_PIN_10
#define CL2_GPIO_Port GPIOE
#define CR3_Pin GPIO_PIN_11
#define CR3_GPIO_Port GPIOE
#define CL3_Pin GPIO_PIN_12
#define CL3_GPIO_Port GPIOE
#define CR4_Pin GPIO_PIN_13
#define CR4_GPIO_Port GPIOE
#define CL4_Pin GPIO_PIN_14
#define CL4_GPIO_Port GPIOE
#define ML_Encoder1_Pin GPIO_PIN_12
#define ML_Encoder1_GPIO_Port GPIOD
#define ML_Encoder2_Pin GPIO_PIN_13
#define ML_Encoder2_GPIO_Port GPIOD
#define USDL_Echo_Pin GPIO_PIN_8
#define USDL_Echo_GPIO_Port GPIOA
#define USDR_Echo_Pin GPIO_PIN_10
#define USDR_Echo_GPIO_Port GPIOA
#define OLED_SCL_Pin GPIO_PIN_6
#define OLED_SCL_GPIO_Port GPIOB
#define OLED_SDA_Pin GPIO_PIN_7
#define OLED_SDA_GPIO_Port GPIOB
#define USDL_Trig_Pin GPIO_PIN_0
#define USDL_Trig_GPIO_Port GPIOE
#define USDR_Trig_Pin GPIO_PIN_1
#define USDR_Trig_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */
#define TODO() do {} while(0)
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
