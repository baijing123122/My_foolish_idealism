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
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "Ins_Task.h"
#include "Check_Task.h"
#include "Ref_Task.h"
#include "Chassis_Task.h"
#include "Super_Cap_Task.h"
#include "Ref_Task.h"
#include "Board_Can_Task.h"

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

/* USER CODE END Variables */
/* Definitions for Ins_Task */
osThreadId_t Ins_TaskHandle;
const osThreadAttr_t Ins_Task_attributes = {
  .name = "Ins_Task",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for Check_Task */
osThreadId_t Check_TaskHandle;
const osThreadAttr_t Check_Task_attributes = {
  .name = "Check_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Chassis_Task */
osThreadId_t Chassis_TaskHandle;
const osThreadAttr_t Chassis_Task_attributes = {
  .name = "Chassis_Task",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for Ref_Task */
osThreadId_t Ref_TaskHandle;
const osThreadAttr_t Ref_Task_attributes = {
  .name = "Ref_Task",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Super_Cap_Task */
osThreadId_t Super_Cap_TaskHandle;
const osThreadAttr_t Super_Cap_Task_attributes = {
  .name = "Super_Cap_Task",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Board_Can_Task */
osThreadId_t Board_Can_TaskHandle;
const osThreadAttr_t Board_Can_Task_attributes = {
  .name = "Board_Can_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void Start_Ins_Task(void *argument);
void Start_Check_Task(void *argument);
void Start_Chassis_Task(void *argument);
void Start_Ref_Task(void *argument);
void Start_Super_Cap_Task(void *argument);
void Start_Board_Can_Task(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Ins_Task */
  Ins_TaskHandle = osThreadNew(Start_Ins_Task, NULL, &Ins_Task_attributes);

  /* creation of Check_Task */
  Check_TaskHandle = osThreadNew(Start_Check_Task, NULL, &Check_Task_attributes);

  /* creation of Chassis_Task */
  Chassis_TaskHandle = osThreadNew(Start_Chassis_Task, NULL, &Chassis_Task_attributes);

  /* creation of Ref_Task */
  Ref_TaskHandle = osThreadNew(Start_Ref_Task, NULL, &Ref_Task_attributes);

  /* creation of Super_Cap_Task */
  Super_Cap_TaskHandle = osThreadNew(Start_Super_Cap_Task, NULL, &Super_Cap_Task_attributes);

  /* creation of Board_Can_Task */
  Board_Can_TaskHandle = osThreadNew(Start_Board_Can_Task, NULL, &Board_Can_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */

  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_Start_Ins_Task */
/**
  * @brief  Function implementing the Ins_Task thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_Start_Ins_Task */
void Start_Ins_Task(void *argument)
{
  /* USER CODE BEGIN Start_Ins_Task */
	
	INS_Init();
	
  /* Infinite loop */
  for(;;)
  {
		
		INS_Task();
		
    osDelay(1);
  }
  /* USER CODE END Start_Ins_Task */
}

/* USER CODE BEGIN Header_Start_Check_Task */
/**
* @brief Function implementing the Check_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Check_Task */
void Start_Check_Task(void *argument)
{
  /* USER CODE BEGIN Start_Check_Task */
	Check_Init();

  /* Infinite loop */
  for(;;)
  {
		Check_Task();
		
    osDelay(1);
  }
  /* USER CODE END Start_Check_Task */
}

/* USER CODE BEGIN Header_Start_Chassis_Task */
/**
* @brief Function implementing the Chassis_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Chassis_Task */
void Start_Chassis_Task(void *argument)
{
  /* USER CODE BEGIN Start_Chassis_Task */
  Chassis_Init();
  /* Infinite loop */
  for(;;)
  {
    Chassis_Task();
    osDelay(1);
  }
  /* USER CODE END Start_Chassis_Task */
}

/* USER CODE BEGIN Header_Start_Ref_Task */
/**
* @brief Function implementing the Ref_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Ref_Task */
void Start_Ref_Task(void *argument)
{
  /* USER CODE BEGIN Start_Ref_Task */
	Ref_Init();
  /* Infinite loop */
  for(;;)
  {
		Ref_Task();
		
    osDelay(1);
  }
  /* USER CODE END Start_Ref_Task */
}

/* USER CODE BEGIN Header_Start_Super_Cap_Task */
/**
* @brief Function implementing the Super_Cap_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Super_Cap_Task */
void Start_Super_Cap_Task(void *argument)
{
  /* USER CODE BEGIN Start_Super_Cap_Task */
	Super_Cap_Init();
	
  /* Infinite loop */
  for(;;)
	{
		Super_Cap_Task();
		
    osDelay(1);
  }
  /* USER CODE END Start_Super_Cap_Task */
}

/* USER CODE BEGIN Header_Start_Board_Can_Task */
/**
* @brief Function implementing the Board_Can_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Board_Can_Task */
void Start_Board_Can_Task(void *argument)
{
  /* USER CODE BEGIN Start_Board_Can_Task */
	
	Board_Can_Init();
	
  /* Infinite loop */
  for(;;)
  {
		
		Board_Can_Task();
		
    osDelay(1);
  }
  /* USER CODE END Start_Board_Can_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */


/* USER CODE END Application */

