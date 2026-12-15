
#ifndef INC_IMU_H_
#define INC_IMU_H_

#include "main.h"

extern float accel_roll;
extern float accel_pitch;
extern float roll_gyro;
extern float pitch_gyro;
extern const float dt;
extern float gyro_raw_x,gyro_raw_y,gyro_raw_z;
extern float gyro_offset_x,gyro_offset_y,gyro_offset_z;
extern float gyro_cal_x,gyro_cal_y,gyro_cal_z;
void accel_angle(void);
void gyro_angle();
void gyro_calibration();
void accel_calibration();

#endif
