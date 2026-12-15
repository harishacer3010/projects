/*
 * mixer.h
 *
 *  Created on: Dec 4, 2026
 *      Author: ADMIN
 */

#ifndef INC_MIXER_H_
#define INC_MIXER_H_
#include "main.h"
#include "receiver.h"
extern volatile uint16_t m1,m2,m3,m4;
void pwm_init();
void motor_update();
void arm_status();
#endif /* INC_MIXER_H_ */
