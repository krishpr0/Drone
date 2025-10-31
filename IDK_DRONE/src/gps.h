#ifndef GPS_H
#define GPS_H

void init_gps();
bool gps_fix();
void read_gps(float* lat, float* lon);

#endif