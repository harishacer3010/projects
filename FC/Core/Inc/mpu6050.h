/*
 * MPU6050.H
 *
 *  Created on: Dec 1, 2026
 *      Author: ADMIN
 */

#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_

#include "main.h"


#define mpu_addr (0x68<<1)
#define who_am_i 0x75
#define power 0x6B
#define sample_rate 0x19
#define dlpf 0x1A
#define gyroscope_config 0x1B
#define accelerometer_config 0x1C
#define accelerometer_data 0x3B
#define gyroscope_data 0x43
#define int_pin 0x37
#define int_en 0x38
extern uint8_t c;
extern uint8_t pwr;
extern uint8_t data;
extern uint8_t sampling_rate;
extern uint8_t filter;
extern uint8_t gyro_range;
extern uint8_t accel_range;
extern uint8_t gyro_config;
extern uint8_t accel_config;
extern uint8_t tst;
extern uint8_t data_buffer[14];
extern float  accel_x;
extern float accel_y;
extern float accel_z;
extern float gyro_x;
extern float gyro_y;
extern float gyro_z;
extern float accel_res;
extern uint8_t int_status;
extern volatile uint8_t mpu_dma_busy;
extern volatile uint8_t mpu_dma_complete;

HAL_StatusTypeDef i2c_init();
void mpu6050_init();
void mpu6050_dma();
void process_data();

#endif /* INC_MPU6050_H_ */
