#ifndef PID_H
#define PID_H

#include <PID_v1.h>


extern double roll_setpoint, roll_output, roll_pv;
extern double pitch_setpoint, pitch_output, pitch_pv;
extern double yaw_setpoint, yaw_output, yaw_pv;
extern double alt_setpoint, alt_output, alt_pv;
extern double pos_x_setpoint, pos_x_output, pos_x_pv;
extern double pos_y_setpoint, pos_y_output, pos_y_pv;


void init_pids();
void update_roll_pid(double input);
void update_pitch_pid(double input);
void update_yaw_pid(double input);
void update_alt_pid(double input);
void update_pos_x_pid(double input);
void update_pos_y_pid(double input);


#endif