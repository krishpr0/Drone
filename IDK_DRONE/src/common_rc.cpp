#include "common_rc.h"

float map_rc(uint16_t val) {
  return (val - 1500.0f) / 500.0f;
}

uint8_t crc8_dvb_s2(uint8_t crc, uint8_t a) {
  crc ^= a;
  for (int i = 0; i < 8; i++) {
    if (crc & 0x80) {
      crc = (crc << 1) ^ 0xD5;
    } else {
      crc <<= 1;
    }
  }
  return crc;
}