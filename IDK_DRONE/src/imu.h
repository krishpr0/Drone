#ifndef IMU_H
#define IMU_H

void init_imu();
void read_imu(float* roll, float* pitch, float* yaw);

#endif