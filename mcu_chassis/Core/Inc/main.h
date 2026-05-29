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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define lu3_Pin GPIO_PIN_3
#define lu3_GPIO_Port GPIOE
#define lu4_Pin GPIO_PIN_5
#define lu4_GPIO_Port GPIOE
#define lu2_Pin GPIO_PIN_0
#define lu2_GPIO_Port GPIOC
#define lu1_Pin GPIO_PIN_2
#define lu1_GPIO_Port GPIOC
#define TRIG3_Pin GPIO_PIN_2
#define TRIG3_GPIO_Port GPIOA
#define Ain2_Pin GPIO_PIN_4
#define Ain2_GPIO_Port GPIOA
#define encoder_2_Pin GPIO_PIN_5
#define encoder_2_GPIO_Port GPIOA
#define encoder_1_Pin GPIO_PIN_6
#define encoder_1_GPIO_Port GPIOA
#define Bin2_Pin GPIO_PIN_4
#define Bin2_GPIO_Port GPIOC
#define key4_Pin GPIO_PIN_0
#define key4_GPIO_Port GPIOB
#define key3_Pin GPIO_PIN_7
#define key3_GPIO_Port GPIOE
#define TRIG1_Pin GPIO_PIN_8
#define TRIG1_GPIO_Port GPIOE
#define ECHO1_Pin GPIO_PIN_9
#define ECHO1_GPIO_Port GPIOE
#define key2_Pin GPIO_PIN_11
#define key2_GPIO_Port GPIOE
#define key1_Pin GPIO_PIN_13
#define key1_GPIO_Port GPIOE
#define ECHO4_Pin GPIO_PIN_14
#define ECHO4_GPIO_Port GPIOB
#define TRIG4_Pin GPIO_PIN_15
#define TRIG4_GPIO_Port GPIOB
#define motor2_Pin GPIO_PIN_14
#define motor2_GPIO_Port GPIOD
#define motord1_Pin GPIO_PIN_15
#define motord1_GPIO_Port GPIOD
#define motorpwm2_Pin GPIO_PIN_6
#define motorpwm2_GPIO_Port GPIOC
#define motorpwm1_Pin GPIO_PIN_7
#define motorpwm1_GPIO_Port GPIOC
#define Buzzer_Pin GPIO_PIN_9
#define Buzzer_GPIO_Port GPIOC
#define lu6_Pin GPIO_PIN_11
#define lu6_GPIO_Port GPIOC
#define lu7_Pin GPIO_PIN_12
#define lu7_GPIO_Port GPIOC
#define ECHO2_Pin GPIO_PIN_8
#define ECHO2_GPIO_Port GPIOB
#define THRG2_Pin GPIO_PIN_9
#define THRG2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
