///*
// * pid.h
// *
// *  Created on: Dec 4, 2026
// *      Author: ADMIN
// */
//
//#ifndef INC_PID_H_
//#define INC_PID_H_
//
//#include "main.h"
//#include"receiver.h"
//
//extern float roll,pitch,yaw;
//extern float sum_roll;
//extern float sum_pitch;
//extern float sum_yaw;
//
//void pid();
//#endif /* INC_PID_H_ */
/*
 * pid.h  -- cascaded PID: angle (outer) -> rate (inner) -> motor correction (us)
 */
//#ifndef INC_PID_H_
//#define INC_PID_H_
//
// the below one is working

//#include "main.h"
//#include "receiver.h"
//
//extern float roll, pitch, yaw;
//
///* outputs to the mixer (us) */
//extern float sum_roll, sum_pitch, sum_yaw;
//
///* debug visibility (add these to print_json to see what is happening inside) */
//extern float rate_sp_roll, rate_sp_pitch, rate_sp_yaw;   /* outer loop output, deg/s   */
//extern float i_roll, i_pitch, i_yaw;                     /* integrator contents, us    */
//
//void pid_init(void);
//void pid_reset(void);
//void pid(void);
//
//#endif /* INC_PID_H_ */
/*
 * pid.h  -- cascaded PID: angle (outer) -> rate (inner) -> motor correction (us)
 *           All gains live in pid_params and are tunable at runtime (see gcs_tune.c)
 */

#ifndef INC_PID_H_
#define INC_PID_H_

#include "main.h"
#include "receiver.h"

extern float roll, pitch, yaw;

/* outputs to the mixer (us) */
extern float sum_roll, sum_pitch, sum_yaw;

/* debug visibility (add these to print_json to see what is happening inside) */
extern float rate_sp_roll, rate_sp_pitch, rate_sp_yaw;   /* outer loop output, deg/s   */
extern float i_roll, i_pitch, i_yaw;                     /* integrator contents, us    */

/* ---------------- tunable parameters ----------------
 * IMPORTANT: this struct must contain ONLY floats (it is stored to flash as-is).
 * If you add/remove a field, also update the table in gcs_tune.c; the stored
 * record is rejected automatically when sizeof() changes.                      */
typedef struct {
    float kp, ki, kd;
    float i_limit;      /* integrator clamp, us                 */
    float out_limit;    /* output clamp of the rate PID, us     */
} pid_gains_t;

typedef struct {
    pid_gains_t roll;           /* inner (rate) loop */
    pid_gains_t pitch;
    pid_gains_t yaw;
    float angle_kp_roll;        /* outer loop, (deg/s) per deg */
    float angle_kp_pitch;
    float max_rate_rp;          /* outer loop output limit, deg/s */
    float d_alpha;              /* D-term low-pass coefficient, 0..1 (1 = no filter) */
} pid_params_t;

#define PID_PARAMS_DEFAULT {                                                        \
    .roll  = { .kp = 0.8f, .ki = 0.5f, .kd = 0.005f, .i_limit = 100.0f, .out_limit = 250.0f }, \
    .pitch = { .kp = 0.8f, .ki = 0.5f, .kd = 0.005f, .i_limit = 100.0f, .out_limit = 250.0f }, \
    .yaw   = { .kp = 1.5f, .ki = 0.3f, .kd = 0.0f,   .i_limit = 50.0f,  .out_limit = 150.0f }, \
    .angle_kp_roll  = 4.0f,                                                         \
    .angle_kp_pitch = 4.0f,                                                         \
    .max_rate_rp    = 200.0f,                                                       \
    .d_alpha        = 0.2f                                                          \
}

extern pid_params_t pid_params;

void pid_init(void);
void pid_reset(void);
void pid(void);

#endif /* INC_PID_H_ */
