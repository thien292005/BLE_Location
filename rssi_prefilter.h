#ifndef RSSI_PREFILTER_H
#define RSSI_PREFILTER_H

#include <stdint.h>
#include <stdbool.h>

#define PREFILTER_WINDOW_SIZE 20 
#define OUTLIER_THRESHOLD_SQ  1.44f 

typedef struct {
    int8_t buffer[PREFILTER_WINDOW_SIZE];
    uint8_t index;  
    uint8_t count; 
} rssi_prefilter_t;

void prefilter_init(rssi_prefilter_t *filter);

bool prefilter_process(rssi_prefilter_t *filter, int8_t new_rssi, float *filtered_val);

#endif