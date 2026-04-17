#ifndef DIS_COMPENSATION_H
#define DIS_COMPENSATION_H

#include <math.h>
#include <stdint.h>

typedef struct {
    float c_12;
    float c_13;
    float c_23;
} compensation_t;

typedef struct {
    float r_1;
    float r_2;
    float r_3;
} radius_t;

int8_t check_case (compensation_t *c, radius_t *r,float d_12, float d_13, float d_23);

#endif

