/*
 * mpu6050.c
 *
 *  Created on: Dec 1, 2026
 *      Author: ADMIN
 */

#include "mpu6050.h"
#include "math.h"
extern I2C_HandleTypeDef hi2c1;
uint8_t c;
uint8_t pwr=0x00;
uint8_t data;
uint8_t sampling_rate=0;
uint8_t filter=1;
uint8_t gyro_range =1;
uint8_t accel_range =(3<<3);
uint8_t gyro_config=0x18;
uint8_t accel_config = 0x18;
uint8_t int_pin_cfg =0x00;
uint8_t int_en_cfg=0x01;
uint8_t tst;
uint8_t data_buffer[14];
int16_t ax;
int16_t ay;
int16_t az;
int16_t gx;
int16_t gy;
int16_t gz;
float accel_res;
float  accel_x;
float accel_y;
float accel_z;
float gyro_x;
float gyro_y;
float gyro_z;
volatile uint8_t mpu_dma_busy = 0;
volatile uint8_t mpu_dma_complete = 0;
uint8_t int_status;


HAL_StatusTypeDef i2c_init()
{
	if(HAL_I2C_IsDeviceReady(&hi2c1, mpu_addr, 5, 100)!=HAL_OK)
	{
		return HAL_ERROR;
	}
	return HAL_OK;
}
void mpu6050_init()
{
//	uint8_t reset = 0x80;
//	HAL_I2C_Mem_Write(&hi2c1, mpu_addr, power, 1, &reset, 1, 100);
	HAL_I2C_Mem_Read(&hi2c1,mpu_addr,who_am_i, 1, &data, 1, 100);
	HAL_I2C_Mem_Write(&hi2c1,mpu_addr,power, 1, &pwr, 1, 100);
    HAL_Delay(10);
	HAL_I2C_Mem_Read(&hi2c1,mpu_addr,who_am_i, 1, &data, 1, 100);

	HAL_I2C_Mem_Write(&hi2c1,mpu_addr,sample_rate, 1, &sampling_rate, 1, 100);
	HAL_I2C_Mem_Write(&hi2c1,mpu_addr,dlpf,1, &filter, 1, 100);
	HAL_I2C_Mem_Read(&hi2c1,mpu_addr,dlpf, 1, &tst, 1, 100);
	HAL_I2C_Mem_Write(&hi2c1,mpu_addr,gyroscope_config,1, &gyro_config, 1, 100);
	HAL_I2C_Mem_Write(&hi2c1,mpu_addr,accelerometer_config,1, &accel_config, 1, 100);
	HAL_I2C_Mem_Write(&hi2c1,mpu_addr,int_pin,1, &int_pin_cfg, 1, 100);
	HAL_I2C_Mem_Write(&hi2c1,mpu_addr,int_en,1, &int_en_cfg, 1, 100);

}
void mpu6050_dma()
{
	mpu_dma_busy=1;
	if(HAL_I2C_Mem_Read_DMA(&hi2c1, mpu_addr, accelerometer_data, 1, data_buffer, 14)!=HAL_OK)
	{
        mpu_dma_busy = 0;

	}


}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1)
    {
        mpu_dma_complete = 1;
        mpu_dma_busy=0;
    }
}
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1)
    {
        mpu_dma_busy = 0;
    }
}
void process_data()
{
	ax=(int16_t)((data_buffer[0]<<8)|data_buffer[1]);
	ay=(int16_t)((data_buffer[2]<<8)|data_buffer[3]);
	az=(int16_t)((data_buffer[4]<<8)|data_buffer[5]);
	gx=(int16_t)((data_buffer[8]<<8)|data_buffer[9]);
	gy=(int16_t)((data_buffer[10]<<8)|data_buffer[11]);
	gz=(int16_t)((data_buffer[12]<<8)|data_buffer[13]);

	accel_x=ax/2048.0f;
	accel_y=ay/2048.0f;
	accel_z=az/2048.0f;
	gyro_x=gx/16.4f;
	gyro_y=gy/16.4f;
	gyro_z=gz/16.4f;

	accel_res=sqrtf((accel_x*accel_x)+(accel_y*accel_y)+(accel_z*accel_z));
}

