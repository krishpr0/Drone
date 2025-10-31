#ifndef FLIHGT_MODES_H
#define FLIGHT_MODES_H


extern float roll_cmd, pitch_cmd, yaw_cmd, throt_cmd;


void update_angle(float rc_r, float rc_p, float rc_y, float rc_t, float r, float pi, float ya);
void update_alt_hold(float rc_r, float rc_p, float rc_y, float rc_t, float r, float pi, float ua, float alt);
void update_pos_hold(float rc_r, float rc_p, float rc_y, float rc_t, float r, float pi, float ya, float alt, float lat, float lon);

#endif