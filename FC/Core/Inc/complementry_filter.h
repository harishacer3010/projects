/*
 * complementry_filter.h
 *
 *  Created on: Dec 2, 2026
 *      Author: ADMIN
 */

#ifndef INC_COMPLEMENTRY_FILTER_H_
#define INC_COMPLEMENTRY_FILTER_H_
#include "main.h"
#include "imu.h"
extern float roll;
extern float pitch;
extern float yaw;
extern float accel_roll;
extern float accel_pitch;
extern float roll_gyro;
extern float pitch_gyro;
void compementry_filter();

#endif /* INC_COMPLEMENTRY_FILTER_H_ */
