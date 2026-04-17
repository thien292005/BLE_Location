#include "trilateration.h"

int8_t trilateration (float x_1, float x_2, float x_3, 
                      float y_1, float y_2, float y_3,
                      float r_1, float r_2, float r_3,
                      location_t *ble) 
{
    float A = 2 * (x_2 - x_1);
    float B = 2 * (y_2 - y_1);
    float C = ((r_1 * r_1) - (r_2 * r_2)) - ((x_1 * x_1) - (x_2 * x_2)) - ((y_1 * y_1) - (y_2 * y_2));
    float D = 2 * (x_3 - x_2);
    float E = 2 * (y_3 - y_2);
    float F = ((r_2 * r_2) - (r_3 * r_3)) - ((x_2 * x_2) - (x_3 * x_3)) - ((y_2 * y_2) - (y_3 * y_3));

    float det = (E*A) - (B*D);
    if (fabsf (det) > 1e-6){
        ble -> x = ((C * E) - (F * B)) / (det);
        ble -> y = ((C * D) - (A * F)) / (-det);
        return 0;
    } else return -1;
}
