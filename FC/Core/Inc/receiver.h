/*
 * receiver.h
 *
 *  Created on: Dec 3, 2026
 *      Author: ADMIN
 */

#ifndef INC_RECEIVER_H_
#define INC_RECEIVER_H_

#include "main.h"


extern volatile uint32_t last_capture ;
extern volatile uint8_t  ch_index ;
extern volatile uint8_t  failsafe ;
extern volatile uint16_t ch1;
extern volatile uint16_t ch2;
extern volatile uint16_t ch3;
extern volatile uint16_t ch4;
extern volatile uint16_t ch5;
extern volatile uint16_t ch6;
extern volatile uint16_t ch7;
extern volatile uint16_t ch8;
extern volatile uint32_t last_change;
extern volatile float roll_sp,pitch_sp,throttel,yaw_sp;
void ppm_init();
void channel();
void setpoint();

#endif /* INC_RECEIVER_H_ */
