#ifndef MIXER_H
#define MIXER_H

void init_mixer();
void init_escs();
void mix_motors(float r, float p, float y, float t, float* motors);
void set_escs(float* motors);
void set_all_escs(float val);
void arm(bool state);

#endif
