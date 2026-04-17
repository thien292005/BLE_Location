
#ifndef BLE_SCANNER_H
#define BLE_SCANNER_H

#include <stdint.h>    
#include <stdbool.h>   
#include "esp_err.h"   /* esp_err_t, ESP_OK         */

                 
#define BLE_NUM_BEACONS 3

#define BEACON1_MAC  { 0x3C, 0x71, 0xBF, 0xB3, 0x13, 0x5A} 
#define BEACON2_MAC  { 0xF8, 0x33, 0x31, 0xA9, 0x3C, 0x32}
#define BEACON3_MAC  { 0xF8, 0x2E, 0x0C, 0xD3, 0xC2, 0x45}


#define BLE_BEACON_TIMEOUT_MS  3000


typedef struct {
    int8_t  rssi;
    bool    valid;
    bool    fresh;
    int64_t last_seen_us;
} ble_beacon_rssi_t;

esp_err_t ble_scanner_init(void);

bool ble_scanner_get_all(ble_beacon_rssi_t out[BLE_NUM_BEACONS]);

#endif