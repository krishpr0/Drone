#ifndef CRSF_PARSER_H
#define CRSF_PARSER_H

#include <Arduino.h>

class CRSFParser {
private:
  HardwareSerial* serial;
  uint8_t buffer[64];
  uint8_t bufIdx;
  uint16_t channels[16];  // RC channels in us (1000-2000)

public:
  void init(HardwareSerial* s) {
    serial = s;
    bufIdx = 0;
    for (int i = 0; i < 16; i++) channels[i] = 1500;
  }

  void update() {
    while (serial->available()) {
      uint8_t c = serial->read();
      if (c == 0xEE && bufIdx == 0) {  // Sync byte
        buffer[bufIdx++] = c;
      } else if (bufIdx > 0) {
        buffer[bufIdx++] = c;
        if (bufIdx >= 64 || (bufIdx >= 11 && buffer[1] == 0x16)) {  // RC frame len
          if (bufIdx >= 11 + 2 * 16 + 2) {  // Header + type + 16ch*2 + CRC
            // Parse channels (simple: assume packed uint16 LE)
            for (int i = 0; i < 16; i++) {
              channels[i] = buffer[3 + i*2] | (buffer[4 + i*2] << 8);
              channels[i] = map(channels[i], 172, 1811, 1000, 2000);  // Scale ELRS raw to PWM
            }
          }
          bufIdx = 0;  // Reset
        }
      }
    }
  }

  uint16_t getChannel(uint8_t ch) { return (ch < 16) ? channels[ch] : 1500; }
};

#endif