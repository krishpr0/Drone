#include <Arduino.h>
#include <math.h>
#include "flight_modes.h"
#include "pid.h"
#include "config.h"

extern float alt_hold_setpoint;
extern float pos_hold_setpoint[2];
float roll_cmd, pitch_cmd, yaw_cmd, throt_cmd;

void update_angle(float rc_r, float rc_p, float rc_y, float rc_t, float r, float pi, float ya) {
  roll_setpoint = rc_r * ANGLE_MAX;
  pitch_setpoint = rc_p * ANGLE_MAX;
  yaw_setpoint = rc_y * YAW_RATE_MAX;

  update_roll_pid(r);
  update_pitch_pid(pi);
  update_yaw_pid(ya);

  throt_cmd = rc_t * (THROT_MAX - THROT_MIN) / 2 + THROT_MIN;
}

void update_alt_hold(float rc_r, float rc_p, float rc_y, float rc_t, float r, float pi, float ya, float alt) {
  update_angle(rc_r, rc_p, rc_y, rc_t, r, pi, ya);
  alt_setpoint = alt_hold_setpoint;
  update_alt_pid(alt);
  throt_cmd += alt_output;
  throt_cmd = constrain(throt_cmd, THROT_MIN, THROT_MAX);
}

void update_pos_hold(float rc_r, float rc_p, float rc_y, float rc_t, float r, float pi, float ya, float alt, float lat, float lon) {
  update_alt_hold(rc_r, rc_p, rc_y, rc_t, r, pi, ya, alt);
  float pos_error_x = (lat - pos_hold_setpoint[0]) * 111139;
  float pos_error_y = (lon - pos_hold_setpoint[1]) * 111139 * cos(lat * M_PI / 180);
  update_pos_x_pid(pos_error_x);
  update_pos_y_pid(pos_error_y);
  roll_setpoint += pos_x_output;
  pitch_setpoint += pos_y_output;
  roll_setpoint = constrain(roll_setpoint, -ANGLE_MAX, ANGLE_MAX);
  pitch_setpoint = constrain(pitch_setpoint, -ANGLE_MAX, ANGLE_MAX);
}