/*
 * complementry_filter.c
 *
 *  Created on: Dec 2, 2026
 *      Author: ADMIN
 */

#include "complementry_filter.h"
float roll;
float pitch;
float yaw;
extern float accel_roll;
extern float accel_pitch;
extern float roll_gyro;
extern float pitch_gyro;
extern float gyro_cal_z;
void compementry_filter()
{
	  roll = 0.98f * (roll + gyro_cal_x * dt)
		         + 0.02f * accel_roll;

		  pitch = 0.98f * (pitch + gyro_cal_y * dt)
		          + 0.02f *accel_pitch;
		  yaw += gyro_cal_z * dt;

}
