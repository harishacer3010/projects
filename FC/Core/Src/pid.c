///*
// * pid.c
// *
// *  Created on: Dec 4, 2026
// *      Author: ADMIN
// */
//
//#include "pid.h"
//#include "complementry_filter.h"
//
//extern float roll,pitch,yaw;
//
//float kpr=0.1f;
//float kir=0.1f;
//float kdr=0.1f;
//
//float kpp=0.1f;
//float kip=0.1f;
//float kdp=0.1f;
//float intergral_roll;
//
//float kpy=0.1f;
//float kiy=0.1f;
//float kdy=0.1f;
//float intergral_pitch;
//
//float error_roll;
//float error_pitch;
//float error_yaw;
//float intergral_yaw;
//
//float previous_error_roll = 0.0f;
//float previous_error_pitch = 0.0f;
//float previous_error_yaw = 0.0f;
//
//float p,i,d;
//
//float pr,ir,dr;
//float pp,ip,dp;
//float py,iy,dy;
//float sum_roll,sum_pitch,sum_yaw;
//
//void pid(){
//	float dt=0.002;
//error_roll=roll_sp-roll;
//error_pitch=pitch_sp-pitch;
//error_yaw=yaw_sp-yaw;
//
//pr=kpr*error_roll;
//intergral_roll+=error_roll*dt;
//ir=kir*intergral_roll;
//dr=kdr*(error_roll-previous_error_roll)/dt;
//previous_error_roll = error_roll;
//
//sum_roll=pr+ir+dr;
//
//pp=kpp*error_pitch;
//intergral_pitch+=error_pitch*dt;
//ip=kip*intergral_pitch;
//dp=kdp*(error_pitch-previous_error_pitch)/dt;
//previous_error_pitch = error_pitch;
//
//sum_pitch=pp+ip+dp;
//
//py=kpy*error_yaw;
//intergral_yaw+=error_yaw*dt;
//iy=kiy*intergral_yaw;
//dy=kdy*(error_yaw-previous_error_yaw)/dt;
//previous_error_yaw = error_yaw;
//
//sum_yaw=py+iy+dy;
//
//}
//
/*
 * pid.c -- cascaded PID
 *
 *   stick angle --> OUTER (angle P) --> rate setpoint (deg/s)
 *   rate setpoint - gyro rate --> INNER (rate PID) --> sum_* (us) --> mixer
 *
 * Yaw is rate-only (stick = deg/s, compared directly with gyro_z).
 * Integrators run ONLY when armed AND throttle is above PID_MIN_THROTTLE,
 * and are clamped, so nothing can wind up on the bench.
 */

//#include "pid.h"
//#include "imu.h"                  /* gyro_cal_x/y/z (deg/s) */
//#include "complementry_filter.h"  /* roll, pitch            */
//
//extern uint8_t armed;             /* defined in mixer.c */
//
//#define MAX_RATE_RP       200.0f   /* deg/s, outer loop limit             */
//#define PID_MIN_THROTTLE 1150.0f   /* integrator enabled above this (us)  */
//
///* ---------- OUTER loop gains: (deg/s) per deg ---------- */
//float kp_angle_roll  = 4.0f;
//float kp_angle_pitch = 4.0f;
//
///* ---------- INNER loop ---------- */
//typedef struct {
//    float kp, ki, kd;
//    float integral;
//    float i_limit;
//    float out_limit;
//    float prev_meas;
//    float d_filt;
//} rate_pid_t;
//
//static rate_pid_t pid_roll_rate  = { .kp = 0.8f, .ki = 0.5f, .kd = 0.005f, .i_limit = 100.0f, .out_limit = 250.0f };
//static rate_pid_t pid_pitch_rate = { .kp = 0.8f, .ki = 0.5f, .kd = 0.005f, .i_limit = 100.0f, .out_limit = 250.0f };
//static rate_pid_t pid_yaw_rate   = { .kp = 1.5f, .ki = 0.3f, .kd = 0.0f,   .i_limit = 50.0f,  .out_limit = 150.0f };
//
//float sum_roll, sum_pitch, sum_yaw;
//float rate_sp_roll, rate_sp_pitch, rate_sp_yaw;
//float i_roll, i_pitch, i_yaw;
//
//static inline float constrainf(float v, float lo, float hi)
//{
//    return (v < lo) ? lo : (v > hi) ? hi : v;
//}
//
//static float rate_pid_update(rate_pid_t *p, float rate_sp, float gyro, float dt, uint8_t integrate)
//{
//    float error = rate_sp - gyro;
//    float pterm = p->kp * error;
//
//    if (integrate)
//    {
//        p->integral += p->ki * error * dt;
//        p->integral  = constrainf(p->integral, -p->i_limit, p->i_limit);
//    }
//    else
//    {
//        p->integral = 0.0f;
//    }
//
//    float d_raw  = -(gyro - p->prev_meas) / dt;      /* D on measurement */
//    p->prev_meas = gyro;
//    p->d_filt   += 0.2f * (d_raw - p->d_filt);
//
//    return constrainf(pterm + p->integral + p->kd * p->d_filt,
//                      -p->out_limit, p->out_limit);
//}
//
//static void rate_pid_reset(rate_pid_t *p)
//{
//    p->integral  = 0.0f;
//    p->prev_meas = 0.0f;
//    p->d_filt    = 0.0f;
//}
//
//void pid_reset(void)
//{
//    rate_pid_reset(&pid_roll_rate);
//    rate_pid_reset(&pid_pitch_rate);
//    rate_pid_reset(&pid_yaw_rate);
//    sum_roll = sum_pitch = sum_yaw = 0.0f;
//    rate_sp_roll = rate_sp_pitch = rate_sp_yaw = 0.0f;
//    i_roll = i_pitch = i_yaw = 0.0f;
//}
//
//void pid_init(void)
//{
//    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
//    DWT->CYCCNT = 0;
//    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
//    pid_reset();
//}
//
//static float get_dt(void)
//{
//    static uint32_t last = 0;
//    uint32_t now = DWT->CYCCNT;
//    float dt = (float)(now - last) / (float)SystemCoreClock;
//    last = now;
//    if (dt < 0.0002f || dt > 0.01f) dt = 0.001f;
//    return dt;
//}
//
//void pid(void)
//{
//    float dt = get_dt();
//
//    if (!armed)
//    {
//        pid_reset();
//        return;
//    }
//
//    uint8_t airborne = (throttel > PID_MIN_THROTTLE);
//
//    /* OUTER: angle error -> desired rate */
//    rate_sp_roll  = constrainf(kp_angle_roll  * (roll_sp  - roll),  -MAX_RATE_RP, MAX_RATE_RP);
//    rate_sp_pitch = constrainf(kp_angle_pitch * (pitch_sp - pitch), -MAX_RATE_RP, MAX_RATE_RP);
//    rate_sp_yaw   = yaw_sp;                          /* already deg/s */
//
//    /* INNER: rate error -> motor correction (us) */
//    sum_roll  = rate_pid_update(&pid_roll_rate,  rate_sp_roll,  gyro_cal_x, dt, airborne);
//    sum_pitch = rate_pid_update(&pid_pitch_rate, rate_sp_pitch, gyro_cal_y, dt, airborne);
//    sum_yaw   = rate_pid_update(&pid_yaw_rate,   rate_sp_yaw,   gyro_cal_z, dt, airborne);
//
//    i_roll  = pid_roll_rate.integral;
//    i_pitch = pid_pitch_rate.integral;
//    i_yaw   = pid_yaw_rate.integral;
//}

//the above one is working
#include "pid.h"
#include "imu.h"                 /* gyro_cal_x/y/z (deg/s) */
#include "complementry_filter.h" /* roll, pitch */

extern uint8_t armed;            /* defined in mixer.c */

#define PID_MIN_THROTTLE 1150.0f /* integrator enabled above this (us) */

/* Live parameters. Statically initialised with defaults so the controller is
 * valid even if gcs_tune_init() is never called; gcs_tune_init() overwrites
 * them with the flash copy if one exists.                                     */
pid_params_t pid_params = PID_PARAMS_DEFAULT;

/* ---------- INNER loop state (gains are in pid_params) ---------- */
typedef struct {
    float integral;
    float prev_meas;
    float d_filt;
} rate_state_t;

static rate_state_t st_roll, st_pitch, st_yaw;

float sum_roll, sum_pitch, sum_yaw;
float rate_sp_roll, rate_sp_pitch, rate_sp_yaw;
float i_roll, i_pitch, i_yaw;

static inline float constrainf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

static float rate_pid_update(const pid_gains_t *g, rate_state_t *s,
                             float rate_sp, float gyro, float dt, uint8_t integrate)
{
    /* take one consistent snapshot of the gains for this cycle */
    const float kp = g->kp, ki = g->ki, kd = g->kd;
    const float i_lim = g->i_limit, o_lim = g->out_limit;

    float error = rate_sp - gyro;
    float pterm = kp * error;

    if (integrate)
    {
        s->integral += ki * error * dt;
        s->integral  = constrainf(s->integral, -i_lim, i_lim);
    }
    else
    {
        s->integral = 0.0f;
    }

    float d_raw = -(gyro - s->prev_meas) / dt;   /* D on measurement */
    s->prev_meas = gyro;
    s->d_filt   += pid_params.d_alpha * (d_raw - s->d_filt);

    return constrainf(pterm + s->integral + kd * s->d_filt, -o_lim, o_lim);
}

static void rate_state_reset(rate_state_t *s)
{
    s->integral  = 0.0f;
    s->prev_meas = 0.0f;
    s->d_filt    = 0.0f;
}

void pid_reset(void)
{
    rate_state_reset(&st_roll);
    rate_state_reset(&st_pitch);
    rate_state_reset(&st_yaw);
    sum_roll = sum_pitch = sum_yaw = 0.0f;
    rate_sp_roll = rate_sp_pitch = rate_sp_yaw = 0.0f;
    i_roll = i_pitch = i_yaw = 0.0f;
}

void pid_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    pid_reset();
}

static float get_dt(void)
{
    static uint32_t last = 0;
    uint32_t now = DWT->CYCCNT;
    float dt = (float)(now - last) / (float)SystemCoreClock;
    last = now;
    if (dt < 0.0002f || dt > 0.01f) dt = 0.001f;
    return dt;
}

void pid(void)
{
    float dt = get_dt();

    if (!armed)
    {
        pid_reset();
        return;
    }

    uint8_t airborne = (throttel > PID_MIN_THROTTLE);

    const float max_rate = pid_params.max_rate_rp;

    /* OUTER: angle error -> desired rate */
    rate_sp_roll  = constrainf(pid_params.angle_kp_roll  * (roll_sp  - roll),  -max_rate, max_rate);
    rate_sp_pitch = constrainf(pid_params.angle_kp_pitch * (pitch_sp - pitch), -max_rate, max_rate);
    rate_sp_yaw   = yaw_sp;     /* already deg/s */

    /* INNER: rate error -> motor correction (us) */
    sum_roll  = rate_pid_update(&pid_params.roll,  &st_roll,  rate_sp_roll,  gyro_cal_x, dt, airborne);
    sum_pitch = rate_pid_update(&pid_params.pitch, &st_pitch, rate_sp_pitch, gyro_cal_y, dt, airborne);
    sum_yaw   = rate_pid_update(&pid_params.yaw,   &st_yaw,   rate_sp_yaw,   gyro_cal_z, dt, airborne);

    i_roll  = st_roll.integral;
    i_pitch = st_pitch.integral;
    i_yaw   = st_yaw.integral;
}
