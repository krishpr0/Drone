#include <PID_v1.h>
#include "pid.h"
#include "config.h"

double roll_setpoint, roll_input, roll_output;
double pitch_setpoint, pitch_input, pitch_output;
double yaw_setpoint, yaw_input, yaw_output;
double alt_setpoint, alt_input, alt_output;
double pos_x_setpoint, pos_x_input, pos_x_output;
double pos_y_setpoint, pos_y_input, pos_y_output;

extern float roll_cmd, pitch_cmd, yaw_cmd, throt_cmd;

PID roll_pid(&roll_input, &roll_output, &roll_setpoint, KP_ROLL, KI_ROLL, KD_ROLL, DIRECT);
PID pitch_pid(&pitch_input, &pitch_output, &pitch_setpoint, KP_PITCH, KI_PITCH, KD_PITCH, DIRECT);
PID yaw_pid(&yaw_input, &yaw_output, &yaw_setpoint, KP_YAW, KI_YAW, KD_YAW, DIRECT);
PID alt_pid(&alt_input, &alt_output, &alt_setpoint, KP_ALT, KI_ALT, KD_ALT, DIRECT);
PID pos_x_pid(&pos_x_input, &pos_x_output, &pos_x_setpoint, KP_POS, KI_POS, KD_POS, DIRECT);
PID pos_y_pid(&pos_y_input, &pos_y_output, &pos_y_setpoint, KP_POS, KI_POS, KD_POS, DIRECT);

void init_pids() {
  roll_pid.SetMode(AUTOMATIC);
  roll_pid.SetSampleTime(1000 / LOOP_FREQ);
  roll_pid.SetOutputLimits(-PID_OUT_MAX, PID_OUT_MAX);

  pitch_pid.SetMode(AUTOMATIC);
  pitch_pid.SetSampleTime(1000 / LOOP_FREQ);
  pitch_pid.SetOutputLimits(-PID_OUT_MAX, PID_OUT_MAX);

  yaw_pid.SetMode(AUTOMATIC);
  yaw_pid.SetSampleTime(1000 / LOOP_FREQ);
  yaw_pid.SetOutputLimits(-PID_OUT_MAX, PID_OUT_MAX);

  alt_pid.SetMode(AUTOMATIC);
  alt_pid.SetSampleTime(1000 / LOOP_FREQ);
  alt_pid.SetOutputLimits(-PID_OUT_MAX, PID_OUT_MAX);

  pos_x_pid.SetMode(AUTOMATIC);
  pos_x_pid.SetSampleTime(1000 / LOOP_FREQ);
  pos_x_pid.SetOutputLimits(-PID_OUT_MAX, PID_OUT_MAX);

  pos_y_pid.SetMode(AUTOMATIC);
  pos_y_pid.SetSampleTime(1000 / LOOP_FREQ);
  pos_y_pid.SetOutputLimits(-PID_OUT_MAX, PID_OUT_MAX);
}

void update_roll_pid(double roll) {
  roll_input = roll;
  roll_pid.Compute();
  roll_cmd = roll_output;
}

void update_pitch_pid(double pitch) {
  pitch_input = pitch;
  pitch_pid.Compute();
  pitch_cmd = pitch_output;
}

void update_yaw_pid(double yaw) {
  yaw_input = yaw;
  yaw_pid.Compute();
  yaw_cmd = yaw_output;
}

void update_alt_pid(double alt) {
  alt_input = alt;
  alt_pid.Compute();
  // alt_output is used directly in flight_modes.cpp
}

void update_pos_x_pid(double pos_x) {
  pos_x_input = pos_x;
  pos_x_pid.Compute();
}

void update_pos_y_pid(double pos_y) {
  pos_y_input = pos_y;
  pos_y_pid.Compute();
}