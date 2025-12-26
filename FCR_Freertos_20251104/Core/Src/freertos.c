/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2022 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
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
#include "bsp.h"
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
osThreadId LEDTaskHandle;
osThreadId MotorTaskHandle;
osThreadId ServoTaskHandle;
osThreadId PosEstimatorTaskHandle;
/* USER CODE END Variables */
osThreadId defaultTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartLEDTask(void const * argument);
void StartMotorTask(void const * argument);
void StartServoTask(void const * argument);
void StartPosEstimatorTask(void const * argument);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}

/* USER CODE END GET_IDLE_TASK_MEMORY */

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
  /* definition and creation of defaultTask */
    osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
    defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */

    osThreadDef(LEDTask, StartLEDTask, osPriorityNormal, 1, 256);
	LEDTaskHandle = osThreadCreate(osThread(LEDTask), NULL);
	
    osThreadDef(ServoTask, StartServoTask, osPriorityNormal, 2, 128);
    ServoTaskHandle = osThreadCreate(osThread(ServoTask), NULL);
	
    osThreadDef(PosEstimatorTask, StartPosEstimatorTask, osPriorityNormal, 3, 128);
    PosEstimatorTaskHandle = osThreadCreate(osThread(PosEstimatorTask), NULL);
	
    osThreadDef(MotorTask, StartMotorTask, osPriorityNormal, 4, 256);
	MotorTaskHandle = osThreadCreate(osThread(MotorTask), NULL);
	
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */

// 打印调试信息
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    DataPlot3();
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

// 电机驱动任务
void StartMotorTask(void const * argument)
{

  for(;;)
  {
//总线舵机测试
//    ArmServo[0].ID = 5;
//    ArmServo[1].ID = 6;
//    ArmServo[2].ID = 7;
//    ArmServo[3].ID = 8;
//    ArmServo[0].Target_Position = 2047+300;
//    ArmServo[0].Target_Velocity = 120;
//    ServoTorqueSwitch(&ArmServo[1],0);
//    ServoTorqueSwitch(&ArmServo[0],0);
//    ArmServo[1].Target_Position = 2047+300;
//    ArmServo[1].Target_Velocity = 120;
//    ArmServo[2].Target_Position = 2047;
//    ArmServo[3].Target_Position = 2047;
//    ServoSyncWrite(&ArmServo[0],5,8);	

// DJI电机测试
//	Motor[0].reverse =-1;
//	Motor[1].reverse =1;
//	Motor[2].reverse =-1;
//	Motor[3].reverse =1;    
//	Motor_CMD(0,MODE_VELOCITY,5000);
//	Motor_CMD(1,MODE_VELOCITY,5000);
//	Motor_CMD(2,MODE_VELOCITY,5000);
//	Motor_CMD(3,MODE_VELOCITY,5000);
//    Enable = (SBUS_Channel[4]>SBUS_Channel_Middle)?1:0;
//	if(Enable)	
//		Motor_set(
//			Motor_Velocity_PID[0].Output,
//			Motor_Velocity_PID[1].Output,
//			Motor_Velocity_PID[2].Output,
//			Motor_Velocity_PID[3].Output);

// 倾转舵机测试    
//      RotorSpinServo[0].SetAngle(&RotorSpinServo[0],90);
//      RotorSpinServo[1].SetAngle(&RotorSpinServo[1],90);

// 光电开关测试
//      d_FL = HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_15);
//	    d_FR = HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_14);
//	    d_RL = HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_13);
//      d_RR = HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_12);

// 旋翼电机测试
//      Rotor_ESC[0].SetThrottle(&Rotor_ESC[0],100);
//      Rotor_ESC[1].SetThrottle(&Rotor_ESC[1],100);

        Control_Map();
        Vehicle_Control(SBUS_Channel[0],SBUS_Channel[1],SBUS_Channel[2],SBUS_Channel[3]);
  }
}


// 舵机状态读取任务
void StartServoTask(void const * argument)
{
  for(;;)
  {
//    for(uint8_t i = 0; i < 4; i++)
//    {
//       FeetechServo_ask(ArmServo[i].ID);
//       osDelay(10);
//    }		
  }
}


// 位置估计任务
void StartPosEstimatorTask(void const * argument)
{
  for(;;)
  {
//    Pos_Estimator(1);
//    osDelay(1);
  }
}


// LED灯带任务
void StartLEDTask(void const * argument)
{
  for(;;)
  {			
    if(Enable)	
    {
      if(Operation_Mode == Hybrid_Mode || ClimbingType == Edge)
      {
        for (uint8_t i = 0; i < LED_num; i++) 
        {
            leds[i].R = 255;
            leds[i].G = 0;
            leds[i].B = 0;
        }
        WS2812_Show(leds, LED_num);
      }
      else if(Operation_Mode == Flying_Mode)
      {
        for (uint8_t i = 0; i < LED_num; i++) 
        {
            leds[i].R = 0;
            leds[i].G = 0;
            leds[i].B = 255;
        }
        WS2812_Show(leds, LED_num);
      }
      else if(Operation_Mode == Climbing_Mode)
      {
        for (uint8_t i = 0; i < LED_num; i++) 
        {
            leds[i].R = 0;
            leds[i].G = 255;
            leds[i].B = 0;
        }
        WS2812_Show(leds, LED_num);
      }   
    }
    else
    {
        for (uint8_t i = 0; i < LED_num; i++) 
        {
            leds[i].R = 0;
            leds[i].G = 0;
            leds[i].B = 0;
        }
        WS2812_Show(leds, LED_num);
    }     
//        for (uint8_t i = 0; i < LED_num; i++) 
//        {
//            leds[i].R = 255;
//            leds[i].G = 0;
//            leds[i].B = 0;
//        }
//        WS2812_Show(leds, LED_num);
  }
}


/* USER CODE END Application */
