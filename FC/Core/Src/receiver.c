///*
// * receiver.c
// *
// *  Created on: Dec 3, 2026
// *      Author: ADMIN
// */

#include "receiver.h"

#define MAX_CH              8
#define TIMEOUT_MS          100
#define THROTTLE_CH         2        // ppm[2] = ch3
#define THROTTLE_FS_MAX_US  950      // throttle <= this => RX failsafe frame
#define FROZEN_ENABLE       0        // set 0 to disable frozen-frame detection
#define FROZEN_MS           2000     // identical frames for this long => failsafe
#define FROZEN_JITTER_US    3        // change smaller than this counts as "no change"

extern TIM_HandleTypeDef htim3;

volatile uint32_t last_capture = 0;   // last good frame time
volatile uint32_t last_change  = 0;   // last time any channel moved
volatile uint8_t  ch_index = 0;
volatile uint8_t  failsafe = 1;
volatile uint16_t ppm[MAX_CH];
static volatile uint16_t ppm_tmp[MAX_CH];
volatile uint16_t ch1, ch2, ch3, ch4, ch5, ch6, ch7, ch8;
volatile float roll_sp,pitch_sp,throttel,yaw_sp;

void ppm_init()
{
    failsafe = 1;
    last_capture = 0;
    last_change = 0;
    HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1);
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
    {
        uint32_t dt = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);

        if (dt > 3000)                              // sync gap: frame ended
        {
            if (ch_index == MAX_CH &&
                ppm_tmp[THROTTLE_CH] > THROTTLE_FS_MAX_US)
            {
                uint32_t now = HAL_GetTick();
                uint8_t moved = (last_change == 0);  // first frame counts as a change

                for (uint8_t i = 0; i < MAX_CH; i++)
                {
                    int32_t d = (int32_t)ppm_tmp[i] - (int32_t)ppm[i];
                    if (d > FROZEN_JITTER_US || d < -FROZEN_JITTER_US)
                        moved = 1;
                    ppm[i] = ppm_tmp[i];
                }
                if (moved) last_change = now;
                last_capture = now;
            }
            ch_index = 0;
        }
        else if (ch_index < MAX_CH)
        {
            if (dt >= 800 && dt <= 2200)
                ppm_tmp[ch_index++] = (uint16_t)dt;
            else
                ch_index = MAX_CH + 1;
        }
    }
}

void channel()
{
    uint32_t now  = HAL_GetTick();
    uint32_t last = last_capture;
    uint32_t chg  = last_change;

    if (last == 0 || (now - last) > TIMEOUT_MS)
        failsafe = 1;                               // no frames / bad frames
#if FROZEN_ENABLE
    else if ((now - chg) > FROZEN_MS)
        failsafe = 1;                               // frames arriving but frozen
#endif
    else
        failsafe = 0;

    if (failsafe)
    {
        ch1 = 1500; ch2 = 1500; ch3 = 1000; ch4 = 1500;
        ch5 = 1000; ch6 = 1000; ch7 = 1000; ch8 = 1000;
    }
    else
    {
        ch1 = ppm[0]; ch2 = ppm[1]; ch3 = ppm[2]; ch4 = ppm[3];
        ch5 = ppm[4]; ch6 = ppm[5]; ch7 = ppm[6]; ch8 = ppm[7];
    }
}
void setpoint()
{
	roll_sp=(((ch1-1500)*(30)/500));
	pitch_sp=(((ch2-1500)*(30)/500));
	yaw_sp=(((ch4-1500)*(30)/500));
	throttel=ch3;
}
