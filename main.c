#include <stdio.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "ble_scanner.h"
#include "rssi_prefilter.h"
#include "rssi.h"
#include "dis_compensation.h"
#include "trilateration.h"
#include "kalman_filter.h"

#define BEACON0_X    0.00f
#define BEACON0_Y    0.00f
#define BEACON1_X    4.00f
#define BEACON1_Y    0.00f
#define BEACON2_X    2.00f
#define BEACON2_Y    3.50f

#define BEACON0_A   (-62.0f)
#define BEACON0_N    (2.50f)
#define BEACON1_A   (-61.0f)
#define BEACON1_N    (2.50f)
#define BEACON2_A   (-63.0f)
#define BEACON2_N    (2.50f)

#define DIST_MIN_M   0.10f
#define DIST_MAX_M  15.00f

#define LOC_PERIOD_MS   100

#define WARN_MISSING_BEACON   1
#define WARN_COMP_ERROR       2
#define WARN_TRI_ERROR        3
#define WARN_KF_RESET         4

#define VALID_B0      (1u << 0)
#define VALID_B1      (1u << 1)
#define VALID_B2      (1u << 2)
#define VALID_TRI     (1u << 3)
#define VALID_KF      (1u << 4)

static const char *TAG = "LOC";

static const float BEACON_DIST_12 = 4.00f;
static const float BEACON_DIST_13 = 4.03f;
static const float BEACON_DIST_23 = 4.03f;

static const float s_A[BLE_NUM_BEACONS] = { BEACON0_A, BEACON1_A, BEACON2_A };
static const float s_N[BLE_NUM_BEACONS] = { BEACON0_N, BEACON1_N, BEACON2_N };

static const float s_bx[BLE_NUM_BEACONS] = { BEACON0_X, BEACON1_X, BEACON2_X };
static const float s_by[BLE_NUM_BEACONS] = { BEACON0_Y, BEACON1_Y, BEACON2_Y };

static void localization_task(void *arg)
{
    rssi_prefilter_t pf[BLE_NUM_BEACONS];
    for (int i = 0; i < BLE_NUM_BEACONS; i++) {
        prefilter_init(&pf[i]);
    }

    kalman_filter_2d_t kf2d;
    kalman_init_2d(&kf2d);

    compensation_t comp;
    memset(&comp, 0, sizeof(comp));

    printf("HEADER,"
           "seq,ts_ms,"
           "r0,r1,r2,"
           "f0,f1,f2,"
           "d0,d1,d2,"
           "dc0,dc1,dc2,"
           "tx,ty,"
           "kx,ky,"
           "valid\r\n");
    fflush(stdout);

    int64_t  last_us = esp_timer_get_time();
    uint32_t seq     = 0;

    ESP_LOGI(TAG, "Localization task started @ %d Hz", 1000 / LOC_PERIOD_MS);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(LOC_PERIOD_MS));

        int64_t now_us  = esp_timer_get_time();
        float   dt_s    = (float)(now_us - last_us) * 1e-6f;
        last_us         = now_us;
        int64_t ts_ms   = now_us / 1000LL;
        seq++;

        uint8_t     valid       = 0;
        int8_t      rssi_raw[3] = { -127, -127, -127 };
        float       rssi_filt[3]= { -127.0f, -127.0f, -127.0f };
        float       dist_raw[3] = { -1.0f, -1.0f, -1.0f };
        float       dist_comp[3]= { -1.0f, -1.0f, -1.0f };
        location_t  tri_pos     = { 0.0f, 0.0f };
        location_t  kf_pos      = { 0.0f, 0.0f };

        ble_beacon_rssi_t rd[BLE_NUM_BEACONS];
        ble_scanner_get_all(rd);

        for (int i = 0; i < BLE_NUM_BEACONS; i++) {
            if (rd[i].valid) {
                rssi_raw[i] = rd[i].rssi;
                valid |= (uint8_t)(1u << i);
            }
        }

        for (int i = 0; i < BLE_NUM_BEACONS; i++) {
            if (valid & (uint8_t)(1u << i)) {
                float fv = 0.0f;
                prefilter_process(&pf[i], rssi_raw[i], &fv);
                rssi_filt[i] = fv;
            }
        }

        for (int i = 0; i < BLE_NUM_BEACONS; i++) {
            if (valid & (uint8_t)(1u << i)) {
                float d = get_distance(rssi_filt[i], s_A[i], s_N[i]);
                if      (d < DIST_MIN_M) d = DIST_MIN_M;
                else if (d > DIST_MAX_M) d = DIST_MAX_M;
                dist_raw[i] = d;
            }
        }

        if ((valid & 0x07u) != 0x07u) {
            printf("WARN,%lu,%lld,%d\r\n",
                   (unsigned long)seq, ts_ms, WARN_MISSING_BEACON);
            goto uart_output;
        }

        {
            radius_t r = {
                .r_1 = dist_raw[0],
                .r_2 = dist_raw[1],
                .r_3 = dist_raw[2]
            };

            int8_t cc = check_case(&comp, &r,
                                   BEACON_DIST_12,
                                   BEACON_DIST_13,
                                   BEACON_DIST_23);

            if (cc < 0) {
                printf("WARN,%lu,%lld,%d\r\n",
                       (unsigned long)seq, ts_ms, WARN_COMP_ERROR);
                dist_comp[0] = dist_raw[0];
                dist_comp[1] = dist_raw[1];
                dist_comp[2] = dist_raw[2];
            } else {
                dist_comp[0] = r.r_1;
                dist_comp[1] = r.r_2;
                dist_comp[2] = r.r_3;
            }
        }

        {
            int8_t tri_ret = trilateration(
                s_bx[0], s_bx[1], s_bx[2],
                s_by[0], s_by[1], s_by[2],
                dist_comp[0], dist_comp[1], dist_comp[2],
                &tri_pos);

            if (tri_ret != 0) {
                printf("WARN,%lu,%lld,%d\r\n",
                       (unsigned long)seq, ts_ms, WARN_TRI_ERROR);
                goto uart_output;
            }

            valid |= VALID_TRI;
        }

        {
            int8_t kf_ret = kalman_update_2d(&kf2d, tri_pos, &kf_pos, dt_s);

            if (kf_ret < 0) {
                printf("WARN,%lu,%lld,%d\r\n",
                       (unsigned long)seq, ts_ms, WARN_KF_RESET);
            }

            if (kf2d.current_state_2 == s3) {
                valid |= VALID_KF;
            }
        }

uart_output:
        printf("LOC,%lu,%lld,"
               "%d,%d,%d,"
               "%.1f,%.1f,%.1f,"
               "%.4f,%.4f,%.4f,"
               "%.4f,%.4f,%.4f,"
               "%.4f,%.4f,"
               "%.4f,%.4f,"
               "%02X\r\n",
               (unsigned long)seq,
               ts_ms,
               (int)rssi_raw[0], (int)rssi_raw[1], (int)rssi_raw[2],
               rssi_filt[0], rssi_filt[1], rssi_filt[2],
               dist_raw[0],  dist_raw[1],  dist_raw[2],
               dist_comp[0], dist_comp[1], dist_comp[2],
               tri_pos.x, tri_pos.y,
               kf_pos.x,  kf_pos.y,
               (unsigned)valid);

        fflush(stdout);

        if (seq % 50 == 0) {
            ESP_LOGI(TAG,
                     "[%lu] KF=(%.2f,%.2f) TRI=(%.2f,%.2f) "
                     "valid=0x%02X dist=(%.2f,%.2f,%.2f)",
                     (unsigned long)seq,
                     kf_pos.x, kf_pos.y,
                     tri_pos.x, tri_pos.y,
                     (unsigned)valid,
                     dist_comp[0], dist_comp[1], dist_comp[2]);
        }
    }
}

void app_main(void)
{
    esp_err_t ret;

    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_LOGI(TAG, "[1/3] NVS OK");

    ret = ble_scanner_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BLE init failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "[2/3] BLE Scanner OK");

    vTaskDelay(pdMS_TO_TICKS(1500));

    BaseType_t tr = xTaskCreate(localization_task, "loc",
                                6144, NULL, 5, NULL);
    if (tr != pdPASS) {
        ESP_LOGE(TAG, "Task create failed");
        return;
    }
    ESP_LOGI(TAG, "[3/3] Localization task started");
}