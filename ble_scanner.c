
#include "ble_scanner.h"

#include <string.h>               
#include "freertos/FreeRTOS.h"     
#include "freertos/semphr.h"      
#include "esp_log.h"               /* ESP_LOGI, ESP_LOGE để in log */
#include "esp_bt.h"                /* esp_bt_controller_init/enable */
#include "esp_bt_main.h"           /* esp_bluedroid_init/enable     */
#include "esp_gap_ble_api.h"       /* esp_ble_gap_*, scan params    */
#include "esp_timer.h"             /* esp_timer_get_time()          */


static const char *TAG = "BLE_SCAN";

static const uint8_t s_beacon_mac[BLE_NUM_BEACONS][6] = {
    BEACON1_MAC,   
    BEACON2_MAC,   
    BEACON3_MAC,  
};

/* ── DỮ LIỆU RSSI DÙNG CHUNG ────────────────────────────────────
 * s_rssi[] được ghi bởi GAP callback (chạy trong BT task)
 * và đọc bởi localization_task (chạy trong task khác)
 * → Cần mutex để tránh race condition                            */
static ble_beacon_rssi_t s_rssi[BLE_NUM_BEACONS];

/* ── MUTEX ───────────────────────────────────────────────────────
 * Mutex = khóa cửa: chỉ 1 task được vào "phòng" tại 1 thời điểm
 * SemaphoreHandle_t là kiểu của FreeRTOS cho mutex/semaphore     */
static SemaphoreHandle_t s_mutex = NULL;


static esp_ble_scan_params_t s_scan_params = {
    .scan_type          = BLE_SCAN_TYPE_PASSIVE,
    .own_addr_type      = BLE_ADDR_TYPE_PUBLIC,
    .scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
    .scan_interval      = 0x50,
    .scan_window        = 0x50,
    .scan_duplicate     = BLE_SCAN_DUPLICATE_DISABLE,
};


static int find_beacon(const uint8_t *bda)
{
    for (int i = 0; i < BLE_NUM_BEACONS; i++) {
        if (memcmp(bda, s_beacon_mac[i], 6) == 0)
            return i;
    }
    return -1;
}


static void gap_event_handler(esp_gap_ble_cb_event_t  event,
                              esp_ble_gap_cb_param_t *param)
{

    switch (event) {
    case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
        if (param->scan_param_cmpl.status == ESP_BT_STATUS_SUCCESS) {
            
            esp_ble_gap_start_scanning(0);
            ESP_LOGI(TAG, "Scan started OK");
        } else {
            ESP_LOGE(TAG, "Scan param failed: %d",
                     param->scan_param_cmpl.status);
        }
        break;

    case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
        if (param->scan_start_cmpl.status == ESP_BT_STATUS_SUCCESS)
            ESP_LOGI(TAG, "Scan running");
        else
            ESP_LOGE(TAG, "Scan start failed: %d",
                     param->scan_start_cmpl.status);
        break;

    case ESP_GAP_BLE_SCAN_RESULT_EVT:
        if (param->scan_rst.search_evt != ESP_GAP_SEARCH_INQ_RES_EVT)
            break;

        /* Tìm xem đây có phải beacon của ta không
         * param->scan_rst.bda = BDA = Bluetooth Device Address (MAC) */
        int idx = find_beacon(param->scan_rst.bda);
        if (idx < 0)
            break;   /* không phải beacon của ta → bỏ qua          */


        if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {

            /* param->scan_rst.rssi trả về int, ép về int8_t (dBm)   */
            s_rssi[idx].rssi         = (int8_t)param->scan_rst.rssi;
            s_rssi[idx].valid        = true;
            s_rssi[idx].fresh        = true;
            /* esp_timer_get_time(): microseconds kể từ khi boot      */
            s_rssi[idx].last_seen_us = esp_timer_get_time();

            /* xSemaphoreGive: trả khóa, cho task khác vào được       */
            xSemaphoreGive(s_mutex);
        }

        /* In log debug (chỉ hiện khi CONFIG_LOG_LEVEL=DEBUG)
         * Bình thường dùng ESP_LOGD để không spam terminal           */
        ESP_LOGD(TAG, "Beacon[%d] MAC:%02X:%02X:%02X:%02X:%02X:%02X RSSI=%ddBm",
                 idx,
                 param->scan_rst.bda[5], param->scan_rst.bda[4],
                 param->scan_rst.bda[3], param->scan_rst.bda[2],
                 param->scan_rst.bda[1], param->scan_rst.bda[0],
                 param->scan_rst.rssi);
        break;

    /* ── EVENT 4: Scan dừng ─────────────────────────────────────
     * Gọi khi esp_ble_gap_stop_scanning() hoặc hết duration      */
    case ESP_GAP_BLE_SCAN_STOP_COMPLETE_EVT:
        ESP_LOGI(TAG, "Scanning stopped");
        break;

    default:
        break;
    }
}


esp_err_t ble_scanner_init(void)
{
    esp_err_t ret;

    /* ── Bước 0: Tạo mutex ──────────────────────────────────────
     * Phải tạo TRƯỚC khi callback có thể chạy
     * xSemaphoreCreateMutex() cấp phát vùng nhớ cho mutex object */
    memset(s_rssi, 0, sizeof(s_rssi));
    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex) {
        ESP_LOGE(TAG, "Cannot create mutex - out of heap");
        return ESP_ERR_NO_MEM;
    }

    /* ── Bước 1: Giải phóng RAM của Classic BT ──────────────────
     * ESP32 có cả Classic BT và BLE chung 1 chip
     * Dự án chỉ dùng BLE → giải phóng ~50KB RAM của Classic BT
     * Gọi TRƯỚC controller_init                                  */
    ret = esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    if (ret != ESP_OK) {
        /* Không fatal: có thể đã được gọi trước đó, chỉ warn     */
        ESP_LOGW(TAG, "mem_release skipped: %s", esp_err_to_name(ret));
    }


    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "controller_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "controller_enable failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bluedroid_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "bluedroid_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bluedroid_enable();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "bluedroid_enable failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* ── Bước 6: Đăng ký GAP callback ───────────────────────────
     * Nói với Bluedroid: "khi có BLE event, gọi hàm này"
     * Từ đây về sau, mọi BLE event đến đều qua gap_event_handler */
    ret = esp_ble_gap_register_callback(gap_event_handler);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "gap register callback failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* ── Bước 7: Đặt scan params ────────────────────────────────
     * Gửi cấu hình quét xuống controller
     * KẾT QUẢ không ngay lập tức: controller xử lý rồi gọi
     * callback với event ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT
     * Trong callback đó ta mới gọi start_scanning                 */
    ret = esp_ble_gap_set_scan_params(&s_scan_params);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "set scan params failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "BLE scanner init OK - waiting for beacons...");
    return ESP_OK;
}

/* ================================================================
 * ble_scanner_get_all()
 *
 * Đọc RSSI của tất cả beacon một cách thread-safe
 * Được gọi bởi localization_task, chạy trong task khác với callback
 * ================================================================ */
bool ble_scanner_get_all(ble_beacon_rssi_t out[BLE_NUM_BEACONS])
{
    bool all_fresh = true;

    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(10)) != pdTRUE)
        return false;

    int64_t now = esp_timer_get_time();

    for (int i = 0; i < BLE_NUM_BEACONS; i++) {
        out[i] = s_rssi[i];
        s_rssi[i].fresh = false;

        int64_t age_ms = (now - s_rssi[i].last_seen_us) / 1000LL;

        if (!s_rssi[i].valid || age_ms > BLE_BEACON_TIMEOUT_MS) {
            out[i].valid  = false;
            out[i].fresh  = false;
            all_fresh     = false;
        } else if (!out[i].fresh) {
            all_fresh = false;
        }
    }

    xSemaphoreGive(s_mutex);
    return all_fresh;
}
