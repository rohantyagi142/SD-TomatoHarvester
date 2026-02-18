/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
extern void home_axis(AxisGPIO axis_gpio);
void StartDefaultTask(void *argument);
void StartHomeSequence(void *argument);
void FreeRTOS_Init(void);
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for HomeSequence */
osThreadId_t HomeSequenceHandle;
const osThreadAttr_t HomeSequence_attributes = {
  .name = "HomeSequence",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern osMutexId_t homing_mutex;
extern uint8_t homing_complete;
extern osSemaphoreId_t usb_rx_semaphore;
extern const AxisGPIO xh_axis;
extern const AxisGPIO y_axis;
extern const AxisGPIO z_axis;
extern uint8_t RxBuffer[];
extern uint32_t RxLength;
/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void FreeRTOS_Init(void) {
	 osKernelInitialize();

	  /* USER CODE BEGIN RTOS_MUTEX */
	  /* add mutexes, ... */
	  homing_mutex = osMutexNew(NULL);
	  /* USER CODE END RTOS_MUTEX */

	  /* USER CODE BEGIN RTOS_SEMAPHORES */
	  /* add semaphores, ... */
	  usb_rx_semaphore = osSemaphoreNew(1, 0, NULL);
	  /* USER CODE END RTOS_SEMAPHORES */

	  /* USER CODE BEGIN RTOS_TIMERS */
	  /* start timers, add new ones, ... */
	  /* USER CODE END RTOS_TIMERS */

	  /* USER CODE BEGIN RTOS_QUEUES */
	  /* add queues, ... */
	  /* USER CODE END RTOS_QUEUES */

	  /* Create the thread(s) */
	  /* creation of defaultTask */
	  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);
	  /* creation of HomeSequence */
	  HomeSequenceHandle = osThreadNew(StartHomeSequence, NULL, &HomeSequence_attributes);
	  /* USER CODE BEGIN RTOS_THREADS */
	  /* add threads, ... */
	  /* USER CODE END RTOS_THREADS */

	  /* USER CODE BEGIN RTOS_EVENTS */
	  /* add events, ... */
	  /* USER CODE END RTOS_EVENTS */

	  /* Start scheduler */
	  osKernelStart();

}
/* USER CODE END FunctionPrototypes */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
	  // Wait here until the USB interrupt releases this semaphore
	      // This uses 0% CPU while waiting!
	      if (osSemaphoreAcquire(usb_rx_semaphore, osWaitForever) == osOK)
	      {
	        // Pass the buffer and length to fix the build error
	        rxprocessing(RxBuffer, RxLength);

	      }
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartHomeSequence */
/**
* @brief Function implementing the HomeSequence thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartHomeSequence */
void StartHomeSequence(void *argument)
{
    // If homing already done, suspend immediately (should never happen)
	if (homing_complete) {
		osThreadTerminate(NULL);  // Use the correct handle
	}

    // --- Take the mutex – no motor commands can run during homing ---
    osMutexAcquire(homing_mutex, osWaitForever);

    // --- Home X (using XH motor, as in your original code) ---
    home_axis(xh_axis);

    // --- Home Y ---
    home_axis(y_axis);

    // --- Home Z ---
    home_axis(z_axis);

    // --- Release mutex – homing is complete ---
    osMutexRelease(homing_mutex);

    homing_complete = 1;



    // --- Suspend this thread forever – it never runs again ---
    osThreadTerminate(NULL);   // or just return;

    while(1) {
            osDelay(1000);
        }
}
/* USER CODE END Application */

