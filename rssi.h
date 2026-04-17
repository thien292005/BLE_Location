#ifndef RSSI_H
#define RSSI_H

#include <stdio.h>
#include <math.h>

float get_rssi (float d, float A, float n);
float get_distance (float rssi, float A, float n);

#endif