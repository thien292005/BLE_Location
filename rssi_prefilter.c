#include "rssi_prefilter.h"

void prefilter_init(rssi_prefilter_t *filter) {
    filter->index = 0;
    filter->count = 0;
}

bool prefilter_process(rssi_prefilter_t *filter, int8_t new_rssi, float *filtered_val) {
    

    if (filter->count < 3) {
        /* Nạp mù vào bộ đệm */
        filter->buffer[filter->index] = new_rssi;
        filter->index = (filter->index + 1) % PREFILTER_WINDOW_SIZE;
        filter->count++;

        /* Tính Mean sơ bộ */
        float sum = 0.0f;
        for (int i = 0; i < filter->count; i++) {
            sum += (float)filter->buffer[i];
        }
        *filtered_val = sum / (float)filter->count;
        return true; 
    }

    /* ==========================================================
     * GIAI ĐOẠN 2: TÍNH TOÁN NGƯỠNG TRÊN DỮ LIỆU CŨ (SẠCH)
     * Vá Bug #1: Tính Mean và Variance TRƯỚC KHI nạp new_rssi
     * ========================================================== */
    float sum = 0.0f;
    for (int i = 0; i < filter->count; i++) {
        sum += (float)filter->buffer[i];
    }
    float clean_mean = sum / (float)filter->count;

    float variance = 0.0f;
    for (int i = 0; i < filter->count; i++) {
        float diff = (float)filter->buffer[i] - clean_mean;
        variance += (diff * diff); 
    }
    variance /= (float)filter->count;

    /* ==========================================================
     * GIAI ĐOẠN 3: KIỂM DUYỆT (INNOVATION GATING)
     * ========================================================== */
    float threshold_sq = OUTLIER_THRESHOLD_SQ * variance;
    float diff_new = (float)new_rssi - clean_mean;

    if ((diff_new * diff_new) <= threshold_sq) {
        /* TRƯỜNG HỢP A: MẪU SẠCH 
         * 1. Nạp vào mảng để làm vốn cho chu kỳ sau.
         * 2. Đầu ra chính là dữ liệu thô xịn để Kalman ăn. */
         
        filter->buffer[filter->index] = new_rssi;
        filter->index = (filter->index + 1) % PREFILTER_WINDOW_SIZE;
        if (filter->count < PREFILTER_WINDOW_SIZE) {
            filter->count++;
        }

        *filtered_val = (float)new_rssi;
        return true;

    } else {
        /* TRƯỜNG HỢP B: MẪU NHIỄU (OUTLIER)
         * 1. TỪ CHỐI nạp vào mảng. Mảng giữ nguyên độ trong sạch.
         * 2. Đầu ra là clean_mean để "đóng thế" (Vá Bug #2: Nuôi sống Kalman) */
         
        *filtered_val = clean_mean;
        
        /* Trả về TRUE để main.c vẫn gọi kalman_1() bình thường, 
         * giữ nhịp thời gian Delta T. */
        return true; 
    }
}