/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "usb_device.h"
#include "FreeRTOSConfig.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */



/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define false 0
#define true 1
#define HOME_SPEED 90
#define MAX_SPEED_ARR 50    // Moderate top speed
#define MIN_SPEED_ARR 600   // Safe starting speed
#define RAMP_WINDOW   750  // 750 steps of acceleration
#define HOME_CHECK 200000
// The arm starts at the minimum speed and then progressively gets faster to the maximum speed
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim1; // Timer 1 - use for delay_us and is the overall system timer
TIM_HandleTypeDef htim2; // Timer 2 - use for interrupts, specifically for the motors
// Timer 6 is used to increment the tick, as a time base for the system

/* USER CODE BEGIN PV */
osSemaphoreId_t usb_rx_semaphore;

extern uint8_t RxBuffer[];
extern uint32_t RxLength;
extern volatile uint8_t dataReceived;
Command cmds[] = {
	{"FX", FX},
	{"RX", RX},
	{"FY", FY},
	{"RY", RY},
	{"FZ", FZ},
	{"RZ", RZ},
	{"HOME", HOME},
	{"CO", CO},
	{"CORDS", CORDS},
};

volatile Motor x = {0, 0, 0, MOTOR_IDLE};
volatile Motor y = {0, 0, 0, MOTOR_IDLE};
volatile Motor z = {0, 0, 0, MOTOR_IDLE};

uint8_t* HOME_EN = (uint8_t*)"200000";

unsigned int max_cords[3] = {38500,105000,81500};
unsigned int curr_cords[3] = {19250,52500,40750}; /* Int array to track where the arm in steps
* It is currently set at the halfway point between each end of their respective axis, as it will reach there after the homing process
*/
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
extern void FreeRTOS_Init(void);
/* USER CODE BEGIN PFP */
void LIMIT_SANITY(uint8_t pair);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim1);
  HAL_TIM_Base_Start_IT(&htim2);
  uint8_t *args = 0;        //junk value
  HOME(args);               //call home at beginning
  //LIMIT_SANITY(1);

  /* USER CODE END 2 */

  /* Init scheduler */
  FreeRTOS_Init();
  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 63;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */
	__HAL_RCC_TIM2_CLK_ENABLE();
  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 63;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 60;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_NVIC_SetPriority(TIM2_IRQn, 5, 0);   // priority 5 (safe for FreeRTOS)
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}


/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, Z_DIR_Pin|XL_DIR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, Y_STEP_Pin|LIN_1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(XL_EN_GPIO_Port, XL_EN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, XH_STEP_Pin|XH_DIR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(XH_EN_GPIO_Port, XH_EN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, XL_STEP_Pin|Z_STEP_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, RLED_Pin|YLED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, LIN_2_Pin|Y_DIR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : Z_DIR_Pin XL_DIR_Pin */
  GPIO_InitStruct.Pin = Z_DIR_Pin|XL_DIR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : Z_EN_Pin */
  GPIO_InitStruct.Pin = Z_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(Z_EN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : Y_LIMIT_Pin */
  GPIO_InitStruct.Pin = Y_LIMIT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(Y_LIMIT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : Z_LIMIT_Pin XH_LIMIT_Pin XL_LIMIT_Pin */
  GPIO_InitStruct.Pin = Z_LIMIT_Pin|XH_LIMIT_Pin|XL_LIMIT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : Y_STEP_Pin LIN_1_Pin */
  GPIO_InitStruct.Pin = Y_STEP_Pin|LIN_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : XL_EN_Pin */
  GPIO_InitStruct.Pin = XL_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(XL_EN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : XH_STEP_Pin XH_DIR_Pin */
  GPIO_InitStruct.Pin = XH_STEP_Pin|XH_DIR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : XH_EN_Pin */
  GPIO_InitStruct.Pin = XH_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(XH_EN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : XL_STEP_Pin Z_STEP_Pin */
  GPIO_InitStruct.Pin = XL_STEP_Pin|Z_STEP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pins : RLED_Pin YLED_Pin */
  GPIO_InitStruct.Pin = RLED_Pin|YLED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : STLINK_RX_Pin STLINK_TX_Pin */
  GPIO_InitStruct.Pin = STLINK_RX_Pin|STLINK_TX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : Y_EN_Pin */
  GPIO_InitStruct.Pin = Y_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(Y_EN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LIN_2_Pin Y_DIR_Pin */
  GPIO_InitStruct.Pin = LIN_2_Pin|Y_DIR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*AnalogSwitch Config */
  HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PA1, SYSCFG_SWITCH_PA1_CLOSE);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	 if (htim->Instance == TIM6)
	  {
	    HAL_IncTick();
	  }

    if(htim->Instance == TIM2)
    {
        if (x.state == MOTOR_IDLE && y.state == MOTOR_IDLE && z.state == MOTOR_IDLE) {
        	HAL_TIM_Base_Stop_IT(&htim2); // Stop the timer if nothing is moving
        	return;
        }

        // --- 1. SPEED RAMPING MATH ---
        uint32_t rem = 0, tot = 0, win = 0;
        // Identify lead motor for system speed
        if (x.state != MOTOR_IDLE) { rem = x.steps; tot = x.total_steps; win = x.active_window; }
        if (y.state != MOTOR_IDLE && y.steps > rem) { rem = y.steps; tot = y.total_steps; win = y.active_window; }
        if (z.state != MOTOR_IDLE && z.steps > rem) { rem = z.steps; tot = z.total_steps; win = z.active_window; }

        uint32_t taken = tot - rem;
        uint32_t current_arr = MAX_SPEED_ARR;

        if (win > 0) {
            if (taken < win) // Accelerate
                current_arr = MIN_SPEED_ARR - ((MIN_SPEED_ARR - MAX_SPEED_ARR) * taken / win);
            else if (rem < win) // Decelerate
                current_arr = MAX_SPEED_ARR + ((MIN_SPEED_ARR - MAX_SPEED_ARR) * (win - rem) / win);
        }
        if (current_arr < 50) current_arr = 50;   // prevent zero or too low
        __HAL_TIM_SET_AUTORELOAD(&htim2, current_arr);

        // --- 2. X AXIS (XL & XH) ---
        if (x.state != MOTOR_IDLE) {
            HAL_GPIO_TogglePin(XL_STEP_GPIO_Port, XL_STEP_Pin);
            HAL_GPIO_TogglePin(XH_STEP_GPIO_Port, XH_STEP_Pin);
            if(x.steps-- > 0) {
                if ((x.steps % 2) == 0) curr_cords[0] += (x.state == MOTOR_POS) ? -1 : 1;
            } else {
                HAL_GPIO_WritePin(XL_EN_GPIO_Port, XL_EN_Pin, GPIO_PIN_SET);
                HAL_GPIO_WritePin(XH_EN_GPIO_Port, XH_EN_Pin, GPIO_PIN_SET);
                x.state = MOTOR_IDLE;
                if ((y.state == MOTOR_IDLE) && (z.state == MOTOR_IDLE)){
                	CDC_Transmit_FS((uint8_t*)"FIN\r\n", 5);
                }
            }
        }

        // --- 3. Y AXIS ---
        if (y.state != MOTOR_IDLE) {
            HAL_GPIO_TogglePin(Y_STEP_GPIO_Port, Y_STEP_Pin);
            if(y.steps-- > 0) {
                if ((y.steps % 2) == 0) curr_cords[1] += (y.state == MOTOR_POS) ? -1 : 1;
            } else {
                // HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, GPIO_PIN_SET); // Keep enabled for holding torque
                y.state = MOTOR_IDLE;
                if ((x.state == MOTOR_IDLE) && (z.state == MOTOR_IDLE)){
                	CDC_Transmit_FS((uint8_t*)"FIN\r\n", 5);
                }
            }
        }

        // --- 4. Z AXIS ---
        if (z.state != MOTOR_IDLE) {
            HAL_GPIO_TogglePin(Z_STEP_GPIO_Port, Z_STEP_Pin);
            if(z.steps-- > 0) {
                if ((z.steps % 2) == 0) curr_cords[2] += (z.state == MOTOR_POS) ? -1 : 1;
            } else {
                HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, GPIO_PIN_SET);
                z.state = MOTOR_IDLE;
                if ((x.state == MOTOR_IDLE) && (y.state == MOTOR_IDLE)){
                	CDC_Transmit_FS((uint8_t*)"FIN\r\n", 5);
                }
            }
        }
    }
}

void rxprocessing(uint8_t RxBuffer[], uint32_t RxLength){

	CDC_Transmit_FS((uint8_t*)"ACK\r\n", 5);

	if (RxLength < 64) {
	        RxBuffer[RxLength] = '\0';
	    } else {
	        RxBuffer[63] = '\0';
	    }
    RxBuffer[RxLength] = '\0';

    char *cmd = strtok((char*)RxBuffer, " ");
    char *args = strtok(NULL, "\n");

    // If no arguments provided, point to an empty string
    if (args == NULL) {
        args = "";
    }

    for(int i = 0; i < NUM_CMDS; i++){
        if(strcmp(cmd, cmds[i].cmd) == 0){
            cmds[i].function((uint8_t*)args);
            return;
        }
    }
    CDC_Transmit_FS((uint8_t*)"ERR\r\n", 5);
}

//Forward and Reverse commands left behind for homing and for debug use but not called by Jetson
void FX(uint8_t *args){
	uint32_t s = atoi((const char *) args);

    if (x.state != MOTOR_IDLE) x.state = MOTOR_IDLE;    //turn off motor if on

    if (s == HOME_CHECK) {                         //function called by homing sequence
      s = (max_cords[0] + 10) * 2;             //set steps beyond bounds so it hits limit switch from anywhere
      __HAL_TIM_SET_AUTORELOAD(&htim2, HOME_SPEED);
      //for accel/decel controls
      x.steps = s;
      x.total_steps = s;
      x.active_window = 1;                     // no accel/decel so make window small
    } else {
      if ((curr_cords[0] - s) < 0) return;     //bounds checking
      s*=2;                                   //steps are *2 because one step equals two toggles of step pin
      __HAL_TIM_SET_AUTORELOAD(&htim2, MAX_SPEED_ARR);
      //for accel/decel controls
      x.steps = s;
      x.total_steps = s;
      x.active_window = (s / 2 < RAMP_WINDOW) ? (s / 2) : RAMP_WINDOW; // Triangular if short
    }

    // Enable and Direction
    HAL_GPIO_WritePin(XL_EN_GPIO_Port, XL_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XL_DIR_GPIO_Port, XL_DIR_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(XH_EN_GPIO_Port, XH_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XH_DIR_GPIO_Port, XH_DIR_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
    HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
    x.state = MOTOR_POS;              //set state of motor (starts the motor because timer code runs off state)
}

void RX(uint8_t *args){
    uint32_t s = atoi((const char *) args);

    if (x.state != MOTOR_IDLE) x.state = MOTOR_IDLE;    //turn off motor if on

    if (s == HOME_CHECK) {                         //function called by homing sequence
      s = max_cords[0];         //set steps equal to half the max (divide by 2 to get half then times 2, read comment on line 701)
      __HAL_TIM_SET_AUTORELOAD(&htim2, HOME_SPEED);
      //for accel/decel controls
      x.steps = s;
      x.total_steps = s;
      x.active_window = 1;                     // no accel/decel so make window small
    } else {
      if ((curr_cords[0] + s) > max_cords[0]) return;     //bounds checking
      s*=2;                                   //steps are *2 because one step equals two toggles of step pin
      __HAL_TIM_SET_AUTORELOAD(&htim2, MAX_SPEED_ARR);
      //for accel/decel controls
      x.steps = s;
      x.total_steps = s;
      x.active_window = (s / 2 < RAMP_WINDOW) ? (s / 2) : RAMP_WINDOW; // Triangular if short
    }

    //Enable and Direction
    HAL_GPIO_WritePin(XL_EN_GPIO_Port, XL_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XL_DIR_GPIO_Port, XL_DIR_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XH_EN_GPIO_Port, XH_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XH_DIR_GPIO_Port, XH_DIR_Pin, GPIO_PIN_SET);

    __HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
    HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
    x.state = MOTOR_NEG;              //set state of motor (starts the motor because timer code runs off state)
}

void FY(uint8_t *args) {
	uint32_t s = atoi((const char *) args);

    if (y.state != MOTOR_IDLE) y.state = MOTOR_IDLE;    //turn off motor if on

    if (s == HOME_CHECK) {                         //function called by homing sequence
      s = (max_cords[1] + 10) * 2;             //set steps beyond bounds so it hits limit switch from anywhere
      __HAL_TIM_SET_AUTORELOAD(&htim2, HOME_SPEED);
      //for accel/decel controls
      y.steps = s;
      y.total_steps = s;
      y.active_window = 1;                     // no accel/decel so make window small
    } else {
      if ((curr_cords[1] - s) < 0) return;     //bounds checking
      s*=2;                                   //steps are *2 because one step equals two toggles of step pin
      __HAL_TIM_SET_AUTORELOAD(&htim2, MAX_SPEED_ARR);
      //for accel/decel controls
      y.steps = s;
      y.total_steps = s;
      y.active_window = (s / 2 < RAMP_WINDOW) ? (s / 2) : RAMP_WINDOW; // Triangular if short
    }

    // Enable and Direction
    HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Y_DIR_GPIO_Port, Y_DIR_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
    HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
    y.state = MOTOR_POS;
}


void RY(uint8_t *args) {
    uint32_t s = atoi((const char *) args);

    if (y.state != MOTOR_IDLE) y.state = MOTOR_IDLE;    //turn off motor if on

    if (s == HOME_CHECK) {                         //function called by homing sequence
      s = max_cords[1];         //set steps equal to half the max (divide by 2 to get half then times 2, read comment on line 701)
      __HAL_TIM_SET_AUTORELOAD(&htim2, HOME_SPEED);
      //for accel/decel controls
      y.steps = s;
      y.total_steps = s;
      y.active_window = 1;                     // no accel/decel so make window small
    } else {
      if ((curr_cords[1] + s) > max_cords[1]) return;     //bounds checking
      s*=2;                                   //steps are *2 because one step equals two toggles of step pin
      __HAL_TIM_SET_AUTORELOAD(&htim2, MAX_SPEED_ARR);
      //for accel/decel controls
      y.steps = s;
      y.total_steps = s;
      y.active_window = (s / 2 < RAMP_WINDOW) ? (s / 2) : RAMP_WINDOW; // Triangular if short
    }

    //Enable and Direction
    HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Y_DIR_GPIO_Port, Y_DIR_Pin, GPIO_PIN_SET);

    __HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
    HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
    y.state = MOTOR_NEG;
}

void FZ(uint8_t *args) {
	uint32_t s = atoi((const char *) args);

    if (z.state != MOTOR_IDLE) z.state = MOTOR_IDLE;    //turn off motor if on

    if (s == HOME_CHECK) {                         //function called by homing sequence
      s = (max_cords[2] + 10) * 2;             //set steps beyond bounds so it hits limit switch from anywhere
      __HAL_TIM_SET_AUTORELOAD(&htim2, HOME_SPEED);
      //for accel/decel controls
      z.steps = s;
      z.total_steps = s;
      z.active_window = 1;                     // no accel/decel so make window small
    } else {
      if ((curr_cords[2] - s) < 0) return;     //bounds checking
      s*=2;                                   //steps are *2 because one step equals two toggles of step pin
      __HAL_TIM_SET_AUTORELOAD(&htim2, MAX_SPEED_ARR);
      //for accel/decel controls
      z.steps = s;
      z.total_steps = s;
      z.active_window = (s / 2 < RAMP_WINDOW) ? (s / 2) : RAMP_WINDOW; // Triangular if short
    }

    // Enable and Direction
    HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Z_DIR_GPIO_Port, Z_DIR_Pin, GPIO_PIN_SET);

    __HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
    HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
    z.state = MOTOR_POS;
}

void RZ(uint8_t *args) {
    uint32_t s = atoi((const char *) args);

    if (z.state != MOTOR_IDLE) z.state = MOTOR_IDLE;    //turn off motor if on

    if (s == HOME_CHECK) {                         //function called by homing sequence
      s = max_cords[2];         //set steps equal to half the max (divide by 2 to get half then times 2, read comment on line 701)
      __HAL_TIM_SET_AUTORELOAD(&htim2, HOME_SPEED);
      //for accel/decel controls
      z.steps = s;
      z.total_steps = s;
      z.active_window = 1;                     // no accel/decel so make window small
    } else {
      if ((curr_cords[2] + s) > max_cords[2]) return;     //bounds checking
      s*=2;                                   //steps are *2 because one step equals two toggles of step pin
      __HAL_TIM_SET_AUTORELOAD(&htim2, MAX_SPEED_ARR);
      //for accel/decel controls
      z.steps = s;
      z.total_steps = s;
      z.active_window = (s / 2 < RAMP_WINDOW) ? (s / 2) : RAMP_WINDOW; // Triangular if short
    }

    //Enable and Direction
    HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Z_DIR_GPIO_Port, Z_DIR_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
    HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
    z.state = MOTOR_NEG;
}

void HOME(uint8_t *args){
  //disable all motors except Y because it springs up if you disable it
  HAL_GPIO_WritePin(XL_EN_GPIO_Port, XL_EN_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(XH_EN_GPIO_Port, XH_EN_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, GPIO_PIN_SET);

  //X axis

  FX(HOME_EN);
	while(HAL_GPIO_ReadPin(XL_LIMIT_GPIO_Port, XL_LIMIT_Pin) == GPIO_PIN_RESET) {
		if (x.steps > 2){
			x.steps = max_cords[0];				//reset the steps so if the motor drivers are off but the stm isn't it will indefinitely try to get to the limit switch
		}
	}
  x.state = MOTOR_IDLE;
  HAL_Delay(500);
  RX(HOME_EN);


  //Y axis
  FY(HOME_EN);
 	while(HAL_GPIO_ReadPin(Y_LIMIT_GPIO_Port, Y_LIMIT_Pin) == GPIO_PIN_RESET) {
 		if (y.steps > 2){
 			y.steps = max_cords[1];				//reset the steps so if the motor drivers are off but the stm isn't it will indefinitely try to get to the limit switch
 		}
 	}
   y.state = MOTOR_IDLE;
   HAL_Delay(500);
   RY(HOME_EN);

   //Z axis

  FZ(HOME_EN);
  	  while(HAL_GPIO_ReadPin(Z_LIMIT_GPIO_Port, Z_LIMIT_Pin) == GPIO_PIN_RESET) {
  		if (z.steps > 2){
  			z.steps = max_cords[2];				//reset the steps so if the motor drivers are off but the stm isn't it will indefinitely try to get to the limit switch
  		}
  	}
    z.state = MOTOR_IDLE;
    HAL_Delay(500);
    RZ(HOME_EN);

    HAL_Delay(6000);
  //set current coordinates and signal finished
	curr_cords[0] = 19250;
	curr_cords[1] = 52500;
	curr_cords[2] = 40750;

	CDC_Transmit_FS((uint8_t*)"FIN\r\n", 5);
}

//Move to coordinate location
void CO(uint8_t *args) {
    // 1. Parse arguments (Assumes format: "X Y Z")
    int32_t targets[3];
    char *token = strtok((char *)args, " ");
    for(int i = 0; i < 3 && token != NULL; i++) {
        targets[i] = atoi(token);
        token = strtok(NULL, " ");
    }

    // 2. Prepare each axis
    volatile Motor *motors[3] = {&x, &y, &z};

    for (int i = 0; i < 3; i++) {
        // Stop current move
        motors[i]->state = MOTOR_IDLE;

        int32_t diff = targets[i] - curr_cords[i]; // find the difference between the target
        if ((diff == 0) || (targets[i] > max_cords[i]) || (targets[i] < 0)) continue; // No movement needed for this axis or out of bounds command

        // Determine Direction and set GPIO

        if (diff < 0) { // Moving toward "Forward" (decreasing coordinates)
            motors[i]->state = MOTOR_POS;
            if (i == 0) { // X
            	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
            	HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
                HAL_GPIO_WritePin(XL_DIR_GPIO_Port, XL_DIR_Pin, GPIO_PIN_SET);
                HAL_GPIO_WritePin(XH_DIR_GPIO_Port, XH_DIR_Pin, GPIO_PIN_RESET);
            } else if (i == 1) { // Y
            	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
            	HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
                HAL_GPIO_WritePin(Y_DIR_GPIO_Port, Y_DIR_Pin, GPIO_PIN_RESET);
            } else if (i == 2) { // Z
            	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
            	HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
                HAL_GPIO_WritePin(Z_DIR_GPIO_Port, Z_DIR_Pin, GPIO_PIN_SET);
            }
        } else { // Moving toward "Reverse" (increasing coordinates)
            motors[i]->state = MOTOR_NEG;
            if (i == 0) { // X
            	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
            	HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
                HAL_GPIO_WritePin(XL_DIR_GPIO_Port, XL_DIR_Pin, GPIO_PIN_RESET);
                HAL_GPIO_WritePin(XH_DIR_GPIO_Port, XH_DIR_Pin, GPIO_PIN_SET);
            } else if (i == 1) { // Y
            	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
            	HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
                HAL_GPIO_WritePin(Y_DIR_GPIO_Port, Y_DIR_Pin, GPIO_PIN_SET);
            } else if (i == 2) { // Z
            	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
            	HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
                HAL_GPIO_WritePin(Z_DIR_GPIO_Port, Z_DIR_Pin, GPIO_PIN_RESET);
            }
        }

        // Enable Motor
        if (i == 0) { // X
        	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
        	HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
            HAL_GPIO_WritePin(XL_EN_GPIO_Port, XL_EN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(XH_EN_GPIO_Port, XH_EN_Pin, GPIO_PIN_RESET);
        } else if (i == 1) { // Y
        	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
        	HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
            HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, GPIO_PIN_RESET);
        } else if (i == 2) { // Z
        	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reset counter
        	HAL_TIM_Base_Start_IT(&htim2);    // Start/Restart the timer
            HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, GPIO_PIN_RESET);
        }

        // Set Ramping Variables
        uint32_t dist = (diff < 0) ? -diff : diff; // check if the difference integer is negative, if so flips it to make it positive
        motors[i]->steps = dist * 2; //
        motors[i]->total_steps = dist * 2; //
        motors[i]->active_window = (motors[i]->steps / 2 < RAMP_WINDOW) ? (motors[i]->steps / 2) : RAMP_WINDOW; /* active window variable checks
        */
    }
}

void CORDS(uint8_t *args) {
  char buff[60];

  sprintf(buff, "%u %u %u", curr_cords[0], curr_cords[1], curr_cords[2]);
  CDC_Transmit_FS((uint8_t*)buff, strlen(buff));
}

void LIMIT_SANITY(uint8_t pair){
	while(1){
		if (pair == 1){
			if (HAL_GPIO_ReadPin(XL_LIMIT_GPIO_Port, XL_LIMIT_Pin) == GPIO_PIN_SET){
				HAL_GPIO_TogglePin(RLED_GPIO_Port, RLED_Pin);
			}
		} else if (pair == 2){
			if (HAL_GPIO_ReadPin(XH_LIMIT_GPIO_Port, XH_LIMIT_Pin) == GPIO_PIN_SET){
				HAL_GPIO_TogglePin(RLED_GPIO_Port, RLED_Pin);
			}
		} else if (pair == 3){
			if (HAL_GPIO_ReadPin(Y_LIMIT_GPIO_Port, Y_LIMIT_Pin) == GPIO_PIN_SET){
				HAL_GPIO_TogglePin(RLED_GPIO_Port, RLED_Pin);
			}
		} else if (pair == 4){
			if (HAL_GPIO_ReadPin(Z_LIMIT_GPIO_Port, Z_LIMIT_Pin) == GPIO_PIN_SET){
				HAL_GPIO_TogglePin(RLED_GPIO_Port, RLED_Pin);
			}
		}
	}
}

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */


/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
