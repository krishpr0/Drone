#ifndef COMMON_RC_H
#define COMMON_RC_H

#include <cstdint>

float map_rc(uint16_t val);
uint8_t crc8_dvb_s2(uint8_t crc, uint8_t a);

#endif