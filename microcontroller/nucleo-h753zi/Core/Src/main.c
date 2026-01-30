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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct AxisGPIO {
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

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define false 0
#define true 1
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
unsigned int home_state = 0;
uint8_t closed = 0;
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
	{"ARM", ARM},
	{"CO", CO},
};

volatile Motor x = {0, MOTOR_IDLE};
volatile Motor y = {0, MOTOR_IDLE};
volatile Motor z = {0, MOTOR_IDLE};

const AxisGPIO xh_axis = {
	XH_EN_Pin,
	XH_EN_GPIO_Port,
	XH_DIR_Pin,
	XH_DIR_GPIO_Port,
	GPIO_PIN_SET,
	XH_STEP_Pin,
	XH_STEP_GPIO_Port,
	XL_LIMIT_Pin,
	XL_LIMIT_GPIO_Port,
	38500
};

const AxisGPIO xl_axis = {
	XL_EN_Pin,
	XL_EN_GPIO_Port,
	XL_DIR_Pin,
	XL_DIR_GPIO_Port,
	GPIO_PIN_RESET,
	XL_STEP_Pin,
	XL_STEP_GPIO_Port,
	XL_LIMIT_Pin,
	XL_LIMIT_GPIO_Port,
	38500
};

const AxisGPIO y_axis = {
	Y_EN_Pin,
	Y_EN_GPIO_Port,
	Y_DIR_Pin,
	Y_DIR_GPIO_Port,
	GPIO_PIN_SET,
	Y_STEP_Pin,
	Y_STEP_GPIO_Port,
	Y_LIMIT_Pin,
	Y_LIMIT_GPIO_Port,
	105000
};

const AxisGPIO z_axis = {
	Z_EN_Pin,
	Z_EN_GPIO_Port,
	Z_DIR_Pin,
	Z_DIR_GPIO_Port,
	GPIO_PIN_RESET,
	Z_STEP_Pin,
	Z_STEP_GPIO_Port,
	Z_LIMIT_Pin,
	Z_LIMIT_GPIO_Port,
	81500
};

volatile unsigned int curr_cords[3] = {19250,52500,40750};
volatile unsigned int cords[3] = {0,0,0};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void delay_us(uint32_t us)
{
    uint32_t start = __HAL_TIM_GET_COUNTER(&htim1);
    while((__HAL_TIM_GET_COUNTER(&htim1) - start) < us);
}

// This is a blocking function
void home_axis(AxisGPIO axis_gpio) {

	// Enable the motor and set the direction to the direction that moves the motor towards the limit switch
	HAL_GPIO_WritePin(axis_gpio.motor_en_port, axis_gpio.motor_en_pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(axis_gpio.motor_dir_port, axis_gpio.motor_dir_pin, axis_gpio.extend_dir ? GPIO_PIN_RESET : GPIO_PIN_SET);

	// Home the axis
	while(HAL_GPIO_ReadPin(axis_gpio.limit_port, axis_gpio.limit_pin) == GPIO_PIN_RESET) {
		delay_us(300);
		HAL_GPIO_WritePin(axis_gpio.motor_step_port, axis_gpio.motor_step_pin, GPIO_PIN_SET);
		delay_us(300);
		HAL_GPIO_WritePin(axis_gpio.motor_step_port, axis_gpio.motor_step_pin, GPIO_PIN_RESET);
	}

	HAL_Delay(500);

	// Move the axis to the middle of its range
	HAL_GPIO_WritePin(axis_gpio.motor_dir_port, axis_gpio.motor_dir_pin, axis_gpio.extend_dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	for(unsigned int i = 0; i < (axis_gpio.step_range >> 1); i++) {
		delay_us(150);
		HAL_GPIO_WritePin(axis_gpio.motor_step_port, axis_gpio.motor_step_pin, GPIO_PIN_SET);
		delay_us(150);
		HAL_GPIO_WritePin(axis_gpio.motor_step_port, axis_gpio.motor_step_pin, GPIO_PIN_RESET);
	}

	// Disable motor
	HAL_GPIO_WritePin(axis_gpio.motor_en_port, axis_gpio.motor_en_pin, GPIO_PIN_SET);
}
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
  MX_USB_DEVICE_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim1);
  HAL_TIM_Base_Start_IT(&htim2);

  home_axis(xh_axis);
  home_axis(y_axis);
  home_axis(z_axis);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  if(dataReceived){
	  		 rxprocessing(RxBuffer, RxLength);
	  		 dataReceived = false;
	  	 }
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

  /** Initializes the RCC Oscillators acCOding to the specified parameters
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
  htim1.Init.Prescaler = 10;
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

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 63;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 100;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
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
    if(htim->Instance == TIM2)   // only respond to TIM2
    {
    	//HAL_GPIO_TogglePin(RLED_GPIO_Port, RLED_Pin);
    	if ((x.state == MOTOR_IDLE) && (y.state == MOTOR_IDLE) && (z.state == MOTOR_IDLE)){
    		return;
    	}

    	if (x.state != MOTOR_IDLE){
    		HAL_GPIO_TogglePin(XL_STEP_GPIO_Port, XL_STEP_Pin);
    		HAL_GPIO_TogglePin(XH_STEP_GPIO_Port, XH_STEP_Pin);
    		if(x.steps > 0){
    			--x.steps;
    			if ((x.steps % 2) == 0){	//means one complete toggle completed
    				if (x.state == MOTOR_POS){
    					curr_cords[0]--;
    				} else {
    					curr_cords[0]++;
    				}
    			}
    		} else {
    		    HAL_GPIO_WritePin(XL_EN_GPIO_Port, XL_EN_Pin, GPIO_PIN_SET);
    		    HAL_GPIO_WritePin(XH_EN_GPIO_Port, XH_EN_Pin, GPIO_PIN_SET);
    		    x.state = MOTOR_IDLE;
    		}
    	}

    	if (y.state != MOTOR_IDLE){
    		HAL_GPIO_TogglePin(Y_STEP_GPIO_Port, Y_STEP_Pin);
    		if(y.steps > 0){
    			--y.steps;
    			if ((y.steps % 2) == 0){	//means one complete toggle completed
    				if (y.state == MOTOR_POS){
    					curr_cords[1]--;
    				} else {
    					curr_cords[1]++;
    				}
    			}
    		} else {
    		    //HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, GPIO_PIN_SET);
    		    y.state = MOTOR_IDLE;
    		}
    	}

    	if (z.state != MOTOR_IDLE){
    		HAL_GPIO_TogglePin(Z_STEP_GPIO_Port, Z_STEP_Pin);

    		if(z.steps > 0){
    			--z.steps;
    			if ((z.steps % 2) == 0){	//means one complete toggle completed
    				if (z.state == MOTOR_POS){
    					curr_cords[2]--;
    				} else {
    					curr_cords[2]++;
    				}
    			}
    		} else {
    			HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, GPIO_PIN_SET);
    			z.state = MOTOR_IDLE;
    		}
    	}
    }
}

void rxprocessing(uint8_t RxBuffer[], uint32_t RxLength){
	RxBuffer[RxLength] = '\0';

	char *cmd = strtok((char*)RxBuffer, " ");
	char *args = strtok(NULL, "");

	for(int i = 0; i < NUM_CMDS; i++){
		if(strcmp(cmd, cmds[i].cmd) == 0){
			cmds[i].function((uint8_t*)args);
			return;
		}
	}
}

void FX(uint8_t *args){
	//uint8_t message[] = "Got here\n";
	//uint16_t length = strlen((const char *) args);
	//CDC_Transmit_FS(args, length);
	//HAL_GPIO_WritePin(GPIOD, LD5_Pin, GPIO_PIN_SET);
	if (x.state != MOTOR_IDLE){
		x.state = MOTOR_IDLE;
	}
	HAL_GPIO_WritePin(XL_EN_GPIO_Port, XL_EN_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(XL_DIR_GPIO_Port, XL_DIR_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(XH_EN_GPIO_Port, XH_EN_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(XH_DIR_GPIO_Port, XH_DIR_Pin, GPIO_PIN_RESET);
	x.steps = atoi((const char *) args);		//turns argument from string to decimal
	x.steps *= 2;								//double because turning on and off is one step
	x.state = MOTOR_POS;
}

void RX(uint8_t *args){
	//uint8_t message[] = "Got here\n";
		//uint16_t length = strlen((const char *) args);
		//CDC_Transmit_FS(args, length);
		//HAL_GPIO_WritePin(GPIOD, LD5_Pin, GPIO_PIN_SET);
	if (x.state != MOTOR_IDLE){
		x.state = MOTOR_IDLE;
	}
	HAL_GPIO_WritePin(XL_EN_GPIO_Port, XL_EN_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(XL_DIR_GPIO_Port, XL_DIR_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(XH_EN_GPIO_Port, XH_EN_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(XH_DIR_GPIO_Port, XH_DIR_Pin, GPIO_PIN_SET);
	x.steps = atoi((const char *) args);		//turns argument from string to decimal
	x.steps *= 2;								//double because turning on and off is one step
	x.state = MOTOR_NEG;
}

void FY(uint8_t *args){
	//uint8_t message[] = "Got here\n";
	//uint16_t length = strlen((const char *) args);
	//CDC_Transmit_FS(args, length);
	HAL_GPIO_TogglePin(RLED_GPIO_Port, RLED_Pin);

	if (y.state != MOTOR_IDLE){
		y.state = MOTOR_IDLE;
	}
	HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Y_DIR_GPIO_Port, Y_DIR_Pin, GPIO_PIN_RESET);
	y.steps = atoi((const char *) args);		//turns argument from string to decimal
	y.steps *= 2;								//double because turning on and off is one step
	y.state = MOTOR_POS;
}

void RY(uint8_t *args){
	HAL_GPIO_TogglePin(RLED_GPIO_Port, RLED_Pin);
	if (y.state != MOTOR_IDLE){
			y.state = MOTOR_IDLE;
	}
	HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Y_DIR_GPIO_Port, Y_DIR_Pin, GPIO_PIN_SET);
	y.steps = atoi((const char *) args);		//turns argument from string to decimal
	y.steps *= 2;								//double because turning on and off is one step
	y.state = MOTOR_NEG;
}

void FZ(uint8_t *args){
	//uint8_t message[] = "Got here\n";
	//uint16_t length = strlen((const char *) args);
	//CDC_Transmit_FS(args, length);
	//HAL_GPIO_WritePin(GPIOD, LD5_Pin, GPIO_PIN_SET);

	if (z.state != MOTOR_IDLE){
		z.state = MOTOR_IDLE;
	}
	HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Z_DIR_GPIO_Port, Z_DIR_Pin, GPIO_PIN_SET);
	z.steps = atoi((const char *) args);		//turns argument from string to decimal
	z.steps *= 2;								//double because turning on and off is one step
	z.state = MOTOR_POS;
}

void RZ(uint8_t *args){
	//HAL_GPIO_WritePin(GPIOD, LD5_Pin, GPIO_PIN_RESET);
	if (z.state != MOTOR_IDLE){
		z.state = MOTOR_IDLE;
	}
	HAL_GPIO_WritePin(Z_EN_GPIO_Port, Z_EN_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Z_DIR_GPIO_Port, Z_DIR_Pin, GPIO_PIN_RESET);
	z.steps = atoi((const char *) args);		//turns argument from string to decimal
	z.steps *= 2;								//double because turning on and off is one step
	z.state = MOTOR_NEG;
}

void ARM(uint8_t *args){
	//uint16_t length = strlen((const char *) args);
	//CDC_Transmit_FS(args, length);
	if (closed){
		HAL_GPIO_WritePin(LIN_1_GPIO_Port, LIN_1_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(LIN_2_GPIO_Port, LIN_2_Pin, GPIO_PIN_RESET);
		closed = false;
	} else {
		 HAL_GPIO_WritePin(LIN_1_GPIO_Port, LIN_1_Pin, GPIO_PIN_RESET);
		 HAL_GPIO_WritePin(LIN_2_GPIO_Port, LIN_2_Pin, GPIO_PIN_SET);
		 //HAL_Delay(10000);
		 closed = true;
	}
}

void CO(uint8_t *args) {
	int count = 0;
	int i;
	char args2[12];

	char *command = strtok((char *)args," ");

	while(command != NULL) {
		cords[count++] = atoi(command);
		command = strtok(NULL, " ");
	}
	char message[12];
		itoa(cords[2], (char *) message, 10);
		uint16_t length = strlen((const char *) message);
		CDC_Transmit_FS((unsigned char *)message, length);

	HAL_GPIO_TogglePin(RLED_GPIO_Port, RLED_Pin);

	for (i = 0; i < 3; i++){
		if (cords[i] == curr_cords[i]){
			continue;
		} else if (cords[i] < curr_cords[i]){	//towards limit switch direction (F_)
			itoa((curr_cords[i] - cords[i]), (char *) args2, 10);
			if (i == 0){						//x
				FX((uint8_t *) args2);
			} else if (i == 1){					//y
				FY((uint8_t *) args2);
			} else if (i == 2){					//z
				FZ((uint8_t *) args2);
			}
		} else {								//away from limit switch (R_)
			itoa((cords[i] - curr_cords[i]), (char *) args2, 10);
			if (i == 0){						//x
				if (cords[i] > xh_axis.step_range){
					break;
				}
				RX((uint8_t *) args2);
			} else if (i == 1){					//y
				if (cords[i] > y_axis.step_range){
					break;
				}
				RY((uint8_t *) args2);
			} else if (i == 2){					//z
				if (cords[i] > z_axis.step_range){
					break;
				}
				RZ((uint8_t *) args2);
			}
		}
	}

	/*uint8_t* message;
	itoa(cords[1], (char *) message, 10);
	uint16_t length = strlen((const char *) message);
	CDC_Transmit_FS(message, length);*/
}


/* USER CODE END 4 */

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
