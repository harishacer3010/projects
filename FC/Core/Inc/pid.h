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

void pid_init(void);
void pid_reset(void);
void pid(void);

#endif /* INC_PID_H_ */
