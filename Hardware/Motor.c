#include "stm32f4xx.h"                  // Device header
#include "MPU6050.h"
#include "main.h" 

/* 控制量量纲统一为 -100..100，这里映射到 TIM1 的 CCR(0..8399)。
   为什么不在 PID 里直接输出 0..8400：教程那套 Kp/Ki/Kd/OutOffset
   全是按"满量程=100"整定的，改输出量纲会让这些参数全部失效。 */
#define PWM_SCALE   84      /* 8400 / 100 */


void Motor_L_Set(int16_t pwm)//左轮控制，tim1ch1
{
  if (pwm >= 0) {
    HAL_GPIO_WritePin(LEFT_MOTOR_AIN1_GPIO_Port, LEFT_MOTOR_AIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LEFT_MOTOR_AIN2_GPIO_Port, LEFT_MOTOR_AIN2_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,  pwm * PWM_SCALE);
  } else {
    HAL_GPIO_WritePin(LEFT_MOTOR_AIN1_GPIO_Port, LEFT_MOTOR_AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LEFT_MOTOR_AIN2_GPIO_Port, LEFT_MOTOR_AIN2_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, -pwm * PWM_SCALE);
	}
}
void Motor_R_Set(int16_t pwm)//右轮控制，tim1ch2
{
  if (pwm >= 0) {
    HAL_GPIO_WritePin(RIGHT_MOTOR_BIN1_GPIO_Port, RIGHT_MOTOR_BIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RIGHT_MOTOR_BIN2_GPIO_Port, RIGHT_MOTOR_BIN2_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2,  pwm * PWM_SCALE);
  } else {
    HAL_GPIO_WritePin(RIGHT_MOTOR_BIN1_GPIO_Port, RIGHT_MOTOR_BIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RIGHT_MOTOR_BIN2_GPIO_Port, RIGHT_MOTOR_BIN2_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, -pwm * PWM_SCALE);
  }
}
void Motor_Stop(void)
{
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
}
