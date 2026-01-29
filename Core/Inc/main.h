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
#include "stm32g0xx_hal.h"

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
#define RS485_RE_DE_Pin GPIO_PIN_13
#define RS485_RE_DE_GPIO_Port GPIOC
#define DP_2_Pin GPIO_PIN_0
#define DP_2_GPIO_Port GPIOF
#define DP_1_Pin GPIO_PIN_1
#define DP_1_GPIO_Port GPIOF
#define M_TS6_Pin GPIO_PIN_0
#define M_TS6_GPIO_Port GPIOA
#define M_TS5_Pin GPIO_PIN_1
#define M_TS5_GPIO_Port GPIOA
#define BQ_RST_SHTDWN_Pin GPIO_PIN_4
#define BQ_RST_SHTDWN_GPIO_Port GPIOA
#define TL_Ref_Volt_Pin GPIO_PIN_5
#define TL_Ref_Volt_GPIO_Port GPIOA
#define M_TSM_Pin GPIO_PIN_6
#define M_TSM_GPIO_Port GPIOA
#define CAN_STB_Pin GPIO_PIN_7
#define CAN_STB_GPIO_Port GPIOA
#define DFETOFF_Pin GPIO_PIN_2
#define DFETOFF_GPIO_Port GPIOB
#define M_TS4_Pin GPIO_PIN_10
#define M_TS4_GPIO_Port GPIOB
#define CHG_DETECT_Pin GPIO_PIN_11
#define CHG_DETECT_GPIO_Port GPIOB
#define CHG_DETECT_EXTI_IRQn EXTI4_15_IRQn
#define IGNITION_1_Pin GPIO_PIN_12
#define IGNITION_1_GPIO_Port GPIOB
#define IGNITION_1_EXTI_IRQn EXTI4_15_IRQn
#define EEPROM_HOLD_Pin GPIO_PIN_14
#define EEPROM_HOLD_GPIO_Port GPIOB
#define SPI2_CS_Pin GPIO_PIN_8
#define SPI2_CS_GPIO_Port GPIOA
#define BLE_Power_Pin GPIO_PIN_7
#define BLE_Power_GPIO_Port GPIOC
#define CAN_STB_2_Pin GPIO_PIN_10
#define CAN_STB_2_GPIO_Port GPIOA
#define EEPROM_WP_Pin GPIO_PIN_11
#define EEPROM_WP_GPIO_Port GPIOA
#define LDO_Control_Pin GPIO_PIN_12
#define LDO_Control_GPIO_Port GPIOA
#define BUZZER_Pin GPIO_PIN_15
#define BUZZER_GPIO_Port GPIOA
#define FDCAN1_RX_DBG_Pin GPIO_PIN_0
#define FDCAN1_RX_DBG_GPIO_Port GPIOD
#define FDCAN1_TX_DBG_Pin GPIO_PIN_1
#define FDCAN1_TX_DBG_GPIO_Port GPIOD
#define USART5_RX_RS485_Pin GPIO_PIN_2
#define USART5_RX_RS485_GPIO_Port GPIOD
#define USART5_TX_RS485_Pin GPIO_PIN_3
#define USART5_TX_RS485_GPIO_Port GPIOD
#define PF_LED_Pin GPIO_PIN_3
#define PF_LED_GPIO_Port GPIOB
#define SF_LED_Pin GPIO_PIN_4
#define SF_LED_GPIO_Port GPIOB
#define HEART_BEAT_LED_Pin GPIO_PIN_5
#define HEART_BEAT_LED_GPIO_Port GPIOB
#define DP_3_Pin GPIO_PIN_6
#define DP_3_GPIO_Port GPIOB
#define DP_3_EXTI_IRQn EXTI4_15_IRQn
#define ALERT_Pin GPIO_PIN_9
#define ALERT_GPIO_Port GPIOB
#define ALERT_EXTI_IRQn EXTI4_15_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
