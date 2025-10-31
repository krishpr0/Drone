#ifndef MIXER_H
#define MIXER_H

class Mixer {
public:
  void init(int pin1, int pin2, int pin3, int pin4) {
    // Pins set in main
  }

  void mix(uint16_t throttle, float roll, float pitch, float yaw, bool armed, int16_t* outputs) {
    if (!armed) {
      outputs[0] = outputs[1] = outputs[2] = outputs[3] = 1000;
      return;
    }
    float thr = (throttle - 1000) / 1000.0;  // 0-1
    // QuadX mixing (rates in deg/s, scale to throttle influence)
    outputs[0] = constrain(1000 + thr * 1000 + roll * 10 - pitch * 10 - yaw * 10, 1000, 2000);  // M1 FL
    outputs[1] = constrain(1000 + thr * 1000 - roll * 10 - pitch * 10 + yaw * 10, 1000, 2000);  // M2 FR
    outputs[2] = constrain(1000 + thr * 1000 + roll * 10 + pitch * 10 + yaw * 10, 1000, 2000);  // M3 RL
    outputs[3] = constrain(1000 + thr * 1000 - roll * 10 + pitch * 10 - yaw * 10, 1000, 2000);  // M4 RR
  }
};

#endif