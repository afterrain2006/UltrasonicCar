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
#include "stm32g4xx_hal.h"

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
#define MCU_ECHO_Pin GPIO_PIN_0
#define MCU_ECHO_GPIO_Port GPIOA
#define MCU_ECHO_ADC_Pin GPIO_PIN_1
#define MCU_ECHO_ADC_GPIO_Port GPIOA
#define UART_TX_Pin GPIO_PIN_2
#define UART_TX_GPIO_Port GPIOA
#define UART_RX_Pin GPIO_PIN_3
#define UART_RX_GPIO_Port GPIOA
#define TURN_CTL_Pin GPIO_PIN_4
#define TURN_CTL_GPIO_Port GPIOA
#define L1_Pin GPIO_PIN_5
#define L1_GPIO_Port GPIOA
#define ENC_L_A_Pin GPIO_PIN_6
#define ENC_L_A_GPIO_Port GPIOA
#define ENC_L_B_Pin GPIO_PIN_7
#define ENC_L_B_GPIO_Port GPIOA
#define L2_Pin GPIO_PIN_0
#define L2_GPIO_Port GPIOB
#define L3_Pin GPIO_PIN_1
#define L3_GPIO_Port GPIOB
#define L4_Pin GPIO_PIN_2
#define L4_GPIO_Port GPIOB
#define RUN_EN_Pin GPIO_PIN_10
#define RUN_EN_GPIO_Port GPIOB
#define PROBE_KEY_Pin GPIO_PIN_11
#define PROBE_KEY_GPIO_Port GPIOB
#define LASER_EN_Pin GPIO_PIN_12
#define LASER_EN_GPIO_Port GPIOB
#define MCU_RUN_Pin GPIO_PIN_13
#define MCU_RUN_GPIO_Port GPIOB
#define SER_Pin GPIO_PIN_14
#define SER_GPIO_Port GPIOB
#define MCU_BUZZ_Pin GPIO_PIN_15
#define MCU_BUZZ_GPIO_Port GPIOB
#define MCU_PWM_L1_Pin GPIO_PIN_8
#define MCU_PWM_L1_GPIO_Port GPIOA
#define MCU_PWM_L2_Pin GPIO_PIN_9
#define MCU_PWM_L2_GPIO_Port GPIOA
#define MCU_PWM_R1_Pin GPIO_PIN_10
#define MCU_PWM_R1_GPIO_Port GPIOA
#define MCU_PWM_R2_Pin GPIO_PIN_11
#define MCU_PWM_R2_GPIO_Port GPIOA
#define R1_Pin GPIO_PIN_15
#define R1_GPIO_Port GPIOA
#define R4_Pin GPIO_PIN_3
#define R4_GPIO_Port GPIOB
#define R3_Pin GPIO_PIN_4
#define R3_GPIO_Port GPIOB
#define MCU_TRIG_Pin GPIO_PIN_5
#define MCU_TRIG_GPIO_Port GPIOB
#define ENC_R_A_Pin GPIO_PIN_6
#define ENC_R_A_GPIO_Port GPIOB
#define ENC_R_B_Pin GPIO_PIN_7
#define ENC_R_B_GPIO_Port GPIOB
#define R2_Pin GPIO_PIN_9
#define R2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
