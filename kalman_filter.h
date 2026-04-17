#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <stdio.h>
#include "trilateration.h"
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#define KF_SIGMA_ACC        0.1f    /* Độ lệch chuẩn gia tốc nhiễu  */
#define KF_SIGMA_BLE        0.5f    /* Độ lệch chuẩn đo BLE (m)      */


#define KF_DT_MIN_S         0.005f  /* 5 ms  */
#define KF_DT_MAX_S         2.0f    /* 2 s   */


#define KF_DT               0.2f    /* giữ lại để không break code cũ */


typedef enum {
    init = 0,
    s1,
    s2,
    s3,
} kalman_state_t;

typedef struct {
    float q;
    float r;
    float z;
    float x;
    float p;
    float k;
    float x_prev;
    float z_mean;
    float z_prev;
    uint32_t n;
    bool valid;
    kalman_state_t current_state;
} kalman_filter_t;


typedef struct {
    float r[2][2];
    float p[4][4];
    float a[4][4];      /* rebuild mỗi lần nếu dt thay đổi        */
    float q[4][4];      /* rebuild mỗi lần nếu dt thay đổi        */
    float h[2][4];      /* cố định, chỉ build lần đầu             */
    float x[4];
    float x_prev[4];
    float z[2];
    float z_prev[2];
    float z_mean[2];
    float k[4][2];
    uint32_t n;
    float last_dt;          /* dt của lần update trước (debug)     */
    kalman_state_t current_state_2;
} kalman_filter_2d_t;

/* ============================================================= */
/*  API                                                           */
/* ============================================================= */

void  kalman_init_1    (kalman_filter_t *kf);
float kalman_1         (kalman_filter_t *kf, float rssi_measure);

void  kalman_init_2d   (kalman_filter_2d_t *kf);

/**
 * @brief  Cập nhật bộ lọc Kalman 2-D với dt động.
 *
 * @param kf        Con trỏ bộ lọc
 * @param in        Vị trí đo (x, y) từ trilateration (đơn vị: mét)
 * @param out       Vị trí ước lượng đầu ra
 * @param dt_s      Khoảng thời gian từ lần update trước (đơn vị: giây)
 *                  Gợi ý ESP32: truyền (esp_timer_get_time() - last_us) / 1e6f
 *
 * @return  0   : cập nhật bình thường
 *         -1   : dt nằm ngoài [DT_MIN, DT_MAX] → bộ lọc đã được reset,
 *                out chứa giá trị đo thô
 */
int8_t kalman_update_2d (kalman_filter_2d_t *kf,
                          location_t          in,
                          location_t         *out,
                          float               dt_s);

#endif /* KALMAN_FILTER_H */