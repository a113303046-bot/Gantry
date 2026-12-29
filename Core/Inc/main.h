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
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define SWO_Pin GPIO_PIN_3
#define SWO_GPIO_Port GPIOB
#define LIMIT_TOP_Pin GPIO_PIN_0
#define LIMIT_TOP_GPIO_Port GPIOA
#define LIMIT_BOTTOM_Pin GPIO_PIN_1
#define LIMIT_BOTTOM_GPIO_Port GPIOA
#define X_LIMIT_LEFT_Pin GPIO_PIN_4
#define X_LIMIT_LEFT_GPIO_Port GPIOA
#define X_LIMIT_RIGHT_Pin GPIO_PIN_0
#define X_LIMIT_RIGHT_GPIO_Port GPIOB
#define X_STEP_Pin GPIO_PIN_6
#define X_STEP_GPIO_Port GPIOB
#define X_DIR_Pin GPIO_PIN_7
#define X_DIR_GPIO_Port GPIOC
#define X_ENABLE_Pin GPIO_PIN_10
#define X_ENABLE_GPIO_Port GPIOA
#define Y_ENABLE_Pin GPIO_PIN_5
#define Y_ENABLE_GPIO_Port GPIOC
#define Y_STEP_Pin GPIO_PIN_6
#define Y_STEP_GPIO_Port GPIOC
#define Y_DIR_Pin GPIO_PIN_8
#define Y_DIR_GPIO_Port GPIOC
#define Y_LIMIT_FRONT_Pin GPIO_PIN_10
#define Y_LIMIT_FRONT_GPIO_Port GPIOC
#define Y_LIMIT_BACK_Pin GPIO_PIN_11
#define Y_LIMIT_BACK_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */
/* Continuous motion starts at these RPMs. X and Y hold their start speed. */
#define X_START_RPM 100U
#define Y_START_RPM 100U
#define Z_START_RPM 2U
#define Z_TARGET_RPM 150U

/* Internal pull-ups, switch common to GND. NO presses low, NC presses high. */
#define LIMIT_TOP_PRESSED_STATE GPIO_PIN_RESET
#define LIMIT_BOTTOM_PRESSED_STATE GPIO_PIN_RESET
/* DIR high is assumed to move the gantry up; change to 0U if wiring is reversed. */
#define GANTRY_UP_DIR_HIGH 1U
/* X switches use COM to GND and NO to A2/A3. Set to SET for NC wiring. */
#define X_LIMIT_LEFT_PRESSED_STATE GPIO_PIN_RESET
#define X_LIMIT_RIGHT_PRESSED_STATE GPIO_PIN_RESET
/* Change to 0U if a positive X move goes left. */
#define X_RIGHT_DIR_HIGH 1U
/* Y limit switches: COM to GND, NO to CN7-1 (front) or CN7-2 (back). */
#define Y_LIMIT_FRONT_PRESSED_STATE GPIO_PIN_RESET
#define Y_LIMIT_BACK_PRESSED_STATE GPIO_PIN_RESET
/* Change to 0U if a positive Y move goes towards the back. */
#define Y_FRONT_DIR_HIGH 1U

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
