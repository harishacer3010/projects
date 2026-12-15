/*
 * mixer.c
 *
 *  Created on: Dec 4, 2026
 *      Author: ADMIN
 */


#include "mixer.h"
#include "receiver.h"
#include "pid.h"
volatile uint16_t m1,m2,m3,m4;
extern TIM_HandleTypeDef htim2;
#define ARMED   (ch5 > 1500 && !failsafe)
#define arm_throttel_max 1050
#define MOTOR_OFF    1000     // disarmed
#define MOTOR_IDLE   1100     // armed, minimum throttle spin
uint8_t armed;
void pwm_init()
{
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

}
static uint16_t limit_motor(float value)
{
    if (value > 2000.0f)      value = 2000.0f;
    if (value < MOTOR_IDLE)   value = MOTOR_IDLE;   // never below idle when armed
    return (uint16_t)value;
}
void arm_status()
{
	 if (!(ch5 > 1500) || failsafe)
	    {
	        armed = 0;
	        return;
	    }

	if (!armed && !failsafe && ch3<arm_throttel_max)
	{
		armed=1;
	}

}
void motor_update()
{
	if (armed)          // ARMED
	    {
	        float t = throttel;
	        float r = sum_roll;
	        float p = sum_pitch;
	        float y = sum_yaw;

	        if (t < MOTOR_IDLE) t = MOTOR_IDLE;

	        m1 = limit_motor(t - r + p - y);
	        m2 = limit_motor(t - r - p + y);
	        m3 = limit_motor(t + r - p - y);
	        m4 = limit_motor(t + r + p + y);
	    }
	    else                                  // DISARMED
	    {
	        m1 = m2 = m3 = m4 = MOTOR_OFF;
	    }

	    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, m1);
	    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, m2);
	    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, m3);
	    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, m4);
}
