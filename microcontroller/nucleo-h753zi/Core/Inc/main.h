/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
typedef void (*CmdFunction)(uint8_t *args);

typedef struct {
	char *cmd;
	CmdFunction function;
} Command;



/* USER CODE BEGIN PTD */
typedef enum {
    MOTOR_IDLE,
    MOTOR_POS,
    MOTOR_NEG,
    MOTOR_HOMING
} MotorState;

typedef struct {
    uint32_t steps;
    uint32_t total_steps;
    uint32_t active_window;
    MotorState state;

    // Homing support
    GPIO_TypeDef* limit_port;
    uint16_t      limit_pin;
    GPIO_TypeDef* en_port;      // enable pin port (for Y, Z)
    uint16_t      en_pin;       // enable pin (for Y, Z)
} Motor;

typedef struct  {
	uint16_t motor_en_pin;
	GPIO_TypeDef* motor_en_port;
	uint16_t motor_dir_pin;
	GPIO_TypeDef* motor_dir_port;
	unsigned int extend_dir;  // Whichever GPIO direction moves the motor towards its associated limit switch.
	uint16_t motor_step_pin;
	GPIO_TypeDef* motor_step_port;

	uint16_t limit_pin;
	GPIO_TypeDef* limit_port;

	unsigned long int step_range;  // Range of motor in steps
} AxisGPIO;
/* USER CODE END PTD */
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
void rxprocessing(uint8_t RxBuffer[], uint32_t RxLength);
extern uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len);
void FX(uint8_t *args);
void RX(uint8_t *args);
void FY(uint8_t *args);
void RY(uint8_t *args);
void FZ(uint8_t *args);
void RZ(uint8_t *args);
void ARM(uint8_t *args);
void CO(uint8_t *args);
void CA(uint8_t *args);

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define Z_DIR_Pin GPIO_PIN_2
#define Z_DIR_GPIO_Port GPIOE
#define Z_EN_Pin GPIO_PIN_4
#define Z_EN_GPIO_Port GPIOE
#define XL_DIR_Pin GPIO_PIN_5
#define XL_DIR_GPIO_Port GPIOE
#define Y_LIMIT_Pin GPIO_PIN_6
#define Y_LIMIT_GPIO_Port GPIOE
#define Z_LIMIT_Pin GPIO_PIN_2
#define Z_LIMIT_GPIO_Port GPIOF
#define XH_LIMIT_Pin GPIO_PIN_8
#define XH_LIMIT_GPIO_Port GPIOF
#define XL_LIMIT_Pin GPIO_PIN_9
#define XL_LIMIT_GPIO_Port GPIOF
#define Y_STEP_Pin GPIO_PIN_0
#define Y_STEP_GPIO_Port GPIOC
#define XL_EN_Pin GPIO_PIN_1
#define XL_EN_GPIO_Port GPIOC
#define XH_STEP_Pin GPIO_PIN_1
#define XH_STEP_GPIO_Port GPIOA
#define XH_DIR_Pin GPIO_PIN_4
#define XH_DIR_GPIO_Port GPIOA
#define XH_EN_Pin GPIO_PIN_0
#define XH_EN_GPIO_Port GPIOB
#define XL_STEP_Pin GPIO_PIN_1
#define XL_STEP_GPIO_Port GPIOG
#define RLED_Pin GPIO_PIN_14
#define RLED_GPIO_Port GPIOB
#define STLINK_RX_Pin GPIO_PIN_8
#define STLINK_RX_GPIO_Port GPIOD
#define STLINK_TX_Pin GPIO_PIN_9
#define STLINK_TX_GPIO_Port GPIOD
#define Y_EN_Pin GPIO_PIN_2
#define Y_EN_GPIO_Port GPIOG
#define Z_STEP_Pin GPIO_PIN_3
#define Z_STEP_GPIO_Port GPIOG
#define LIN_1_Pin GPIO_PIN_11
#define LIN_1_GPIO_Port GPIOC
#define LIN_2_Pin GPIO_PIN_2
#define LIN_2_GPIO_Port GPIOD
#define Y_DIR_Pin GPIO_PIN_3
#define Y_DIR_GPIO_Port GPIOD
#define YLED_Pin GPIO_PIN_7
#define YLED_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
#define NUM_CMDS 9

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
