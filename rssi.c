#include "rssi.h"

float get_rssi (float d, float A, float n){
    if (d <= 0) return -1.0f;
    else return (-10 * n * log10f(d) + A);
  }

float get_distance (float rssi, float A, float n){
    if ( n == 0) return -1;
    else return powf(10, (A - rssi) / (10 * n));
}