
#include "imu.h"
#include "mpu6050.h"
#include <math.h>

extern I2C_HandleTypeDef hi2c1;
float accel_roll = 0.0f;
float accel_pitch = 0.0f;
float roll_gyro;
float pitch_gyro;
const float dt = 0.001f;
float accel_roll_offset  = 0.0f;
float accel_pitch_offset = 0.0f;
float gyro_offset_x,gyro_offset_y,gyro_offset_z;
float gyro_cal_x,gyro_cal_y,gyro_cal_z;
void accel_angle(void)
{
    accel_roll = atan2f(accel_y, accel_z) * 57.29578f-accel_roll_offset;

    accel_pitch = atan2f(
        -accel_x,
        sqrtf(accel_y * accel_y + accel_z * accel_z)
    ) * 57.29578f-accel_pitch_offset;
}
void gyro_angle()
{
      gyro_cal_x=gyro_x-gyro_offset_x;
	  gyro_cal_y=gyro_y-gyro_offset_y;
	  gyro_cal_z=gyro_z-gyro_offset_z;

	  roll_gyro  += gyro_cal_x * dt;
	  pitch_gyro += gyro_cal_y * dt;
}
void gyro_calibration(void)
{
    int32_t sx = 0, sy = 0, sz = 0;
    uint16_t good = 0;
    uint8_t buf[6];

    HAL_Delay(100);                                   // let the gyro settle

    for (int i = 0; i < 1000; i++)
    {
        if (HAL_I2C_Mem_Read(&hi2c1, mpu_addr, 0x43, 1, buf, 6, 100) == HAL_OK)
        {
            sx += (int16_t)((buf[0] << 8) | buf[1]);
            sy += (int16_t)((buf[2] << 8) | buf[3]);
            sz += (int16_t)((buf[4] << 8) | buf[5]);
            good++;
        }
        HAL_Delay(2);
    }

    if (good > 0)
    {
        gyro_offset_x = (float)sx / good / 16.4f;
        gyro_offset_y = (float)sy / good / 16.4f;
        gyro_offset_z = (float)sz / good / 16.4f;
    }
}


void accel_calibration(void)
{
    int32_t sx = 0, sy = 0, sz = 0;
    uint16_t good = 0;
    uint8_t buf[6];

    HAL_Delay(100);

    for (int i = 0; i < 1000; i++)
    {
        if (HAL_I2C_Mem_Read(&hi2c1, mpu_addr, accelerometer_data, 1, buf, 6, 100) == HAL_OK)
        {
            sx += (int16_t)((buf[0] << 8) | buf[1]);
            sy += (int16_t)((buf[2] << 8) | buf[3]);
            sz += (int16_t)((buf[4] << 8) | buf[5]);
            good++;
        }
        HAL_Delay(2);
    }

    if (good > 0)
    {
        float ax = (float)sx / good / 2048.0f;
        float ay = (float)sy / good / 2048.0f;
        float az = (float)sz / good / 2048.0f;

        accel_roll_offset  = atan2f(ay, az) * 57.29578f;
        accel_pitch_offset = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
    }
}

