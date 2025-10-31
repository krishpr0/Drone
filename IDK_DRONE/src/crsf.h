#ifndef CRSF_H
#define CRSF_H

#include <Arduino.h>
#include "common_rc.h"

void init_crsf();
void read_crsf(uint16_t* channels);

#endif