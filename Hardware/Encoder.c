#include "stm32f4xx.h"                  // Device header
#include "MPU6050.h"
#include "main.h" 

/* ---- ---- */
int16_t Encoder_Read(TIM_HandleTypeDef *htim)
{
  static int16_t data=0;   
  data = (int16_t)__HAL_TIM_GET_COUNTER(htim);
  
	__HAL_TIM_SET_COUNTER(htim, 0);		/* 只清刚读的那个定时器，不能两个一起清 */
  return data;   
}


