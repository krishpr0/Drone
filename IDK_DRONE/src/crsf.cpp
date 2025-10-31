#include <Arduino.h>
#include "crsf.h"
#include "config.h"

#define CRSF_BAUD 416666
#define CRSF_FRAME_SIZE 26
#define CRSF_CHANNEL_COUNT 8

void init_crsf() {
  Serial1.begin(CRSF_BAUD, SERIAL_8N1, 12, 13); // RX=GPIO12, TX=GPIO13
}

bool crsf_parse_packet(uint8_t* buf, uint16_t* channels) {
  if (buf[0] != 0xC8 || buf[1] != 22 || buf[2] != 0x16) return false;
  uint8_t crc = 0;
  for (int i = 2; i < 24; i++) crc = crc8_dvb_s2(crc, buf[i]);
  if (crc != buf[24]) return false;

  for (int i = 0; i < CRSF_CHANNEL_COUNT; i++) {
    uint16_t word = ((buf[3 + i*2] << 8) | buf[4 + i*2]) & 0x07FF;
    channels[i] = map(word, 172, 1811, 1000, 2000);
  }
  return true;
}

void read_crsf(uint16_t* channels) {
  static uint32_t last_read = 0;
  static uint8_t buffer[CRSF_FRAME_SIZE];
  static uint8_t bufferIndex = 0;
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (bufferIndex == 0 && b != 0xC8) continue;
    buffer[bufferIndex++] = b;
    if (bufferIndex >= CRSF_FRAME_SIZE) {
      if (crsf_parse_packet(buffer, channels)) {
        last_read = millis();
      }
      bufferIndex = 0;
    }
  }
  if (millis() - last_read > 100) {
    for (int i = 0; i < CRSF_CHANNEL_COUNT; i++) channels[i] = 1500;
  }
}