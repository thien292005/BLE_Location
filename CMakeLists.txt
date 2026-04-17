# CMakeLists.txt – đặt ở thư mục main/
#
# Liệt kê tất cả file .c của dự án
# REQUIRES: thư viện ESP-IDF cần thiết
 
idf_component_register(
    SRCS
        "main.c"
        "ble_scanner.c"
        "rssi_prefilter.c"
        "kalman_filter.c"
        "rssi.c"
        "dis_compensation.c"
        "trilateration.c"
    INCLUDE_DIRS
        "."
    REQUIRES
        mbedtls
        esp_http_client
        bt           # Bluetooth stack (controller + Bluedroid)
        nvs_flash    # NVS (bắt buộc cho BT)
        esp_timer    # esp_timer_get_time()
        freertos     # FreeRTOS tasks, queues, semaphores
)
 