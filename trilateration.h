#ifndef TRILATERATION_H
#define TRILATERATION_H

#include <stdint.h>
#include <math.h>

typedef struct {
float x;
float y;
} location_t;

int8_t trilateration (float x_1, float x_2, float x_3, 
                      float y_1, float y_2, float y_3,
                      float r_1, float r_2, float r_3,
                      location_t *ble);

#endif
