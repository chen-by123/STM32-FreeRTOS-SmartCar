/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f1xx_hal_timebase_TIM.c
  * @brief   HAL time base based on the hardware TIM.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_tim.h"

TIM_HandleTypeDef        htim3;

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
  RCC_ClkInitTypeDef    clkconfig;
  uint32_t              uwTimclock = 0;
  uint32_t              uwPrescalerValue = 0;
  uint32_t              pFLatency;

  HAL_NVIC_SetPriority(TIM3_IRQn, TickPriority ,0);

  HAL_NVIC_EnableIRQ(TIM3_IRQn);

  __HAL_RCC_TIM3_CLK_ENABLE();

  HAL_RCC_GetClockConfig(&clkconfig, &pFLatency);

  uwTimclock = 2*HAL_RCC_GetPCLK1Freq();

  uwPrescalerValue = (uint32_t) ((uwTimclock / 1000000U) - 1U);

  htim3.Instance = TIM3;

  htim3.Init.Period = (1000000U / 1000U) - 1U;
  htim3.Init.Prescaler = uwPrescalerValue;
  htim3.Init.ClockDivision = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;

  if(HAL_TIM_Base_Init(&htim3) == HAL_OK)
  {

    return HAL_TIM_Base_Start_IT(&htim3);
  }

  return HAL_ERROR;
}

void HAL_SuspendTick(void)
{

  __HAL_TIM_DISABLE_IT(&htim3, TIM_IT_UPDATE);
}

void HAL_ResumeTick(void)
{

  __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_UPDATE);
}

