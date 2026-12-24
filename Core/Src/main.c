/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2022 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/* USER CODE END Header */

#include "main.h"
#include "cmsis_os.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "oled.h"
#include "stdio.h"
#include "motor.h"
#include "niming.h"
#include "pid.h"

#include "cJSON.h"
#include <string.h>
#include "HC_SR04.h"

#include "mpu6050.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* USER CODE BEGIN PM */

short Encode1Count = 0;
short Encode2Count = 0;
float Motor1Speed = 0.00;
float Motor2Speed = 0.00;
uint16_t TimerCount = 0;

extern tPid pidMotor1Speed;
extern tPid pidMotor2Speed;
extern tPid pidFollow;
extern tPid pidMPU6050YawMovement;
extern uint8_t Usart1_ReadBuf[255];
float p,i,d,a,b;
uint8_t OledString[50];
extern float Mileage;

extern tPid pidHW_Tracking;
extern tPid pidOpenmv_Tracking;

uint8_t g_ucaHW_Read[4] = {0};
int8_t g_cThisState = 0;
int8_t g_cLastState = 0;
float g_fHW_PID_Out;
float g_fHW_PID_Out1;
float g_fHW_PID_Out2;

uint8_t g_ucUsart3ReceiveData;
uint8_t g_ucUsart2ReceiveData;

uint8_t Usart3String[50];
float g_fHC_SR04_Read;
float g_fFollow_PID_Out;

float pitch,roll,yaw;

float  g_fMPU6050YawMovePidOut = 0.00f;
float  g_fMPU6050YawMovePidOut1 = 0.00f;
float  g_fMPU6050YawMovePidOut2 = 0.00f;

uint8_t g_ucMode = 0;

extern int g_lHW_State;

/* USER CODE END PM */

/* USER CODE BEGIN PV */

/* USER CODE END PV */

void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_ADC2_Init();
  MX_USART3_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  OLED_Init();
  OLED_Clear()  	;
  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_4);
  HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_ALL);
  HAL_TIM_Base_Start_IT(&htim2);
  HAL_TIM_Base_Start_IT(&htim4);

  HAL_TIM_Base_Start_IT(&htim1);
  __HAL_UART_ENABLE_IT(&huart1,UART_IT_RXNE);
  PID_init();
  HAL_UART_Receive_IT(&huart3,&g_ucUsart3ReceiveData,1);

  HAL_UART_Receive_IT(&huart2,&g_ucUsart2ReceiveData,1);

  HAL_Delay(500);

  __HAL_UART_ENABLE_IT(&huart2, UART_IT_ERR);

  for(uint8_t i = 0; i < 3 ; i++)
	{
		uint8_t mpu_init_result = MPU_Init();
		if(mpu_init_result == 0)
		{
			printf("In main.c:MPU_Init() was initialized successfully\n");
			sprintf((char*)Usart3String, "In main.c:MPU_Init() was initialized successfully\r\n");
		  HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);
			break;
		}
		if(i == 3-1 )
		{
			printf("In main.c:MPU_Init() failed to initialize last return value: %d\n", mpu_init_result);
			sprintf((char*)Usart3String, "In main.c:MPU_Init() failed to initialize last return value: %d\n", mpu_init_result);
		  HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);
		}
	}

  for(uint8_t i = 0; i < 3 ; i++)
	{
		uint8_t mpu_dmp_init_result = mpu_dmp_init();

		if(mpu_dmp_init_result == 0)
		{
			printf("In main.c:mpu_dmp_init() was initialized successfully\n");
			sprintf((char*)Usart3String, "In main.c:mpu_dmp_init() was initialized successfully\r\n");
		  HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);
			break;
		}
		if(i == 3-1 )
		{
			printf("In main.c: mpu_dmp_init() failed to initialize, last return value: %d\n", mpu_dmp_init_result);
			sprintf((char*)Usart3String, "In main.c: mpu_dmp_init() failed to initialize, last return value: %d\n", mpu_dmp_init_result);
		  HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);
		}
	}

  /* USER CODE END 2 */

  MX_FREERTOS_Init();

  osKernelStart();

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	sprintf((char *)OledString," g_ucMode:%d",g_ucMode);
	OLED_ShowString(0,6,OledString,12);

	sprintf((char *)Usart3String," g_ucMode:%d",g_ucMode);
	HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);

	if(g_ucMode == 0)
	{

		sprintf((char*)OledString, "V1:%.2fV2:%.2f", Motor1Speed,Motor2Speed);
		OLED_ShowString(0,0,OledString,12);

		sprintf((char*)OledString, "Mileage:%.2f", Mileage);
		OLED_ShowString(0,1,OledString,12);

		sprintf((char*)OledString, "U:%.2fV", adcGetBatteryVoltage());
		OLED_ShowString(0,2,OledString,12);

		sprintf((char *)OledString,"HC_SR04:%.2fcm\r\n",HC_SR04_Read());
		OLED_ShowString(0,3,OledString,12);

		sprintf((char *)OledString,"p:%.2f r:%.2f \r\n",pitch,roll);
		OLED_ShowString(0,4,OledString,12);

		sprintf((char *)OledString,"y:%.2f  \r\n",yaw);
		OLED_ShowString(0,5,OledString,12);

		sprintf((char*)Usart3String, "V1:%.2fV2:%.2f", Motor1Speed,Motor2Speed);
		HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);

		sprintf((char*)Usart3String, "Mileage:%.2f", Mileage);
		HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);

		sprintf((char*)Usart3String, "U:%.2fV", adcGetBatteryVoltage());
		HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);

		sprintf((char *)Usart3String,"HC_SR04:%.2fcm\r\n",HC_SR04_Read());
		HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);

		sprintf((char *)Usart3String,"p:%.2f r:%.2f \r\n",pitch,roll);
		HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);

		sprintf((char *)Usart3String,"y:%.2f  \r\n",yaw);
		HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),50);

		motorPidSetSpeed(0,0);
	}
	if(g_ucMode == 1)
	{

	g_ucaHW_Read[0] = READ_HW_OUT_1;
	g_ucaHW_Read[1] = READ_HW_OUT_2;
	g_ucaHW_Read[2] = READ_HW_OUT_3;
	g_ucaHW_Read[3] = READ_HW_OUT_4;

	if(g_ucaHW_Read[0] == 0&&g_ucaHW_Read[1] == 0&&g_ucaHW_Read[2] == 0&&g_ucaHW_Read[3] == 0 )
	{

		g_cThisState = 0;
	}
	else if(g_ucaHW_Read[0] == 0&&g_ucaHW_Read[1] == 1&&g_ucaHW_Read[2] == 0&&g_ucaHW_Read[3] == 0 )
	{

		g_cThisState = -1;
	}
	else if(g_ucaHW_Read[0] == 1&&g_ucaHW_Read[1] == 0&&g_ucaHW_Read[2] == 0&&g_ucaHW_Read[3] == 0 )
	{

		g_cThisState = -2;
	}
	else if(g_ucaHW_Read[0] == 1&&g_ucaHW_Read[1] == 1&&g_ucaHW_Read[2] == 0&&g_ucaHW_Read[3] == 0)
	{

		g_cThisState = -3;
	}
	else if(g_ucaHW_Read[0] == 0&&g_ucaHW_Read[1] == 0&&g_ucaHW_Read[2] == 1&&g_ucaHW_Read[3] == 0 )
	{

		g_cThisState = 1;
	}
	else if(g_ucaHW_Read[0] == 0&&g_ucaHW_Read[1] == 0&&g_ucaHW_Read[2] == 0&&g_ucaHW_Read[3] == 1 )
	{

		g_cThisState = 2;
	}
	else if(g_ucaHW_Read[0] == 0&&g_ucaHW_Read[1] == 0&&g_ucaHW_Read[2] == 1&&g_ucaHW_Read[3] == 1)
	{

		g_cThisState = 3;
	}
	g_fHW_PID_Out = PID_realize(&pidHW_Tracking,g_cThisState);

	g_fHW_PID_Out1 = 3 + g_fHW_PID_Out;
	g_fHW_PID_Out2 = 3 - g_fHW_PID_Out;
	if(g_fHW_PID_Out1 >5) g_fHW_PID_Out1 =5;
	if(g_fHW_PID_Out1 <0) g_fHW_PID_Out1 =0;
	if(g_fHW_PID_Out2 >5) g_fHW_PID_Out2 =5;
	if(g_fHW_PID_Out2 <0) g_fHW_PID_Out2 =0;
	if(g_cThisState != g_cLastState)
	{
		motorPidSetSpeed(g_fHW_PID_Out1,g_fHW_PID_Out2);
	}

	g_cLastState = g_cThisState;

	}
	if(g_ucMode == 2)
	{

	}
	if(g_ucMode == 3)
	{

		if(HC_SR04_Read() > 25)
		{
			motorPidSetSpeed(1,1);
			HAL_Delay(100);
		}
		else{
			motorPidSetSpeed(-1,1);
			HAL_Delay(500);
			if(HC_SR04_Read() > 25)
			{
				motorPidSetSpeed(1,1);
				HAL_Delay(100);
			}
			else{
				motorPidSetSpeed(1,-1);
				HAL_Delay(1000);
				if(HC_SR04_Read() >25)
				{
					 motorPidSetSpeed(1,1);
					HAL_Delay(100);
				}
				else{
					motorPidSetSpeed(-1,-1);
					HAL_Delay(1000);
					motorPidSetSpeed(-1,1);
					HAL_Delay(50);
				}
			}
		}
	}
	if(g_ucMode == 4)
	{

		g_fHC_SR04_Read=HC_SR04_Read();
		if(g_fHC_SR04_Read < 60){
			g_fFollow_PID_Out = PID_realize(&pidFollow,g_fHC_SR04_Read);
			if(g_fFollow_PID_Out > 6) g_fFollow_PID_Out = 6;
			if(g_fFollow_PID_Out < -6) g_fFollow_PID_Out = -6;
			motorPidSetSpeed(g_fFollow_PID_Out,g_fFollow_PID_Out);
		}
		else motorPidSetSpeed(0,0);
		HAL_Delay(10);
	}
	if(g_ucMode == 5)
	{

		sprintf((char *)Usart3String,"pitch:%.2f roll:%.2f yaw:%.2f\r\n",pitch,roll,yaw);
		HAL_UART_Transmit(&huart3,( uint8_t *)Usart3String,strlen(( const  char  *)Usart3String),0xFFFF);

		g_fMPU6050YawMovePidOut = PID_realize(&pidMPU6050YawMovement,yaw);

		g_fMPU6050YawMovePidOut1 = 1.5 + g_fMPU6050YawMovePidOut;
		g_fMPU6050YawMovePidOut2 = 1.5 - g_fMPU6050YawMovePidOut;
		if(g_fMPU6050YawMovePidOut1 >3.5) g_fMPU6050YawMovePidOut1 =3.5;
		if(g_fMPU6050YawMovePidOut1 <0) g_fMPU6050YawMovePidOut1 =0;
		if(g_fMPU6050YawMovePidOut2 >3.5) g_fMPU6050YawMovePidOut2 =3.5;
		if(g_fMPU6050YawMovePidOut2 <0) g_fMPU6050YawMovePidOut2 =0;
		motorPidSetSpeed(g_fMPU6050YawMovePidOut1,g_fMPU6050YawMovePidOut2);

	}
	if(g_ucMode == 6)
	{

		sprintf((char*)OledString, "lHW:%d  ", g_lHW_State);
		OLED_ShowString(0,0,OledString,12);

		g_fHW_PID_Out = PID_realize(&pidOpenmv_Tracking,g_cThisState);

		g_fHW_PID_Out1 = 0.5 + g_fHW_PID_Out;
		g_fHW_PID_Out2 = 0.5 - g_fHW_PID_Out;
		if(g_fHW_PID_Out1 >1.2) g_fHW_PID_Out1 =1.2;
		if(g_fHW_PID_Out1 <0) g_fHW_PID_Out1 =0;
		if(g_fHW_PID_Out2 >1.2) g_fHW_PID_Out2 =1.2;
		if(g_fHW_PID_Out2 <0) g_fHW_PID_Out2 =0;
		if(g_cThisState != g_cLastState)
		{
			motorPidSetSpeed(g_fHW_PID_Out1,g_fHW_PID_Out2);
		}

		g_cLastState = g_cThisState;

	}

   }

  /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
	if(htim == &htim1)
	{
		TimerCount++;
		if(TimerCount %5 == 0)
		{
			Encode1Count = -(short)__HAL_TIM_GET_COUNTER(&htim4);
			Encode2Count = (short)__HAL_TIM_GET_COUNTER(&htim2);
			__HAL_TIM_SET_COUNTER(&htim4,0);
			__HAL_TIM_SET_COUNTER(&htim2,0);

			Motor1Speed = (float)Encode1Count*100/9.6/11/4;
			Motor2Speed = (float)Encode2Count*100/9.6/11/4;
		}
		if(TimerCount %10 == 0)
		{

		   Mileage += 0.02*Motor1Speed*22;

		   Motor_Set(PID_realize(&pidMotor1Speed,Motor1Speed),PID_realize(&pidMotor2Speed,Motor2Speed));
		   TimerCount=0;
		}
	}

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM3) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */

  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */

  /* USER CODE END 6 */
}
#endif
