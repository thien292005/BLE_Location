#include "kalman_filter.h"

/* ============================================================= */
/*  Kalman 1-D  (không thay đổi logic)                           */
/* ============================================================= */

void kalman_init_1(kalman_filter_t *kf) {
    kf->q             = 0;
    kf->current_state = init;
    kf->n             = 0;
}

float kalman_1(kalman_filter_t *kf, float rssi_measure) {
    switch (kf->current_state) {
        case init:
            kf->current_state = s1;
            kf->valid = false;
            return 0;

        case s1:
            kf->n++;
            kf->z      = rssi_measure;
            kf->r      = 0.1f;
            kf->q      = 0.01f;
            kf->x      = rssi_measure;
            kf->p      = 0;
            kf->z_prev = rssi_measure;
            kf->x_prev = rssi_measure;
            kf->current_state = s2;
            kf->valid  = false;
            return kf->x;

        case s2:
            kf->n++;
            kf->x      = rssi_measure;
            kf->z      = rssi_measure;
            kf->z_mean = (kf->z_prev + rssi_measure) / (float)(kf->n);
            kf->p      = (kf->z - kf->z_mean) * (kf->z - kf->z_mean);
            kf->z_prev = rssi_measure;
            kf->x_prev = kf->z_prev;
            kf->current_state = s3;
            kf->valid  = false;
            return kf->x;

        case s3:
            kf->n++;
            kf->z      = rssi_measure;
            kf->z_mean = kf->z_mean + ((kf->z - kf->z_mean) / (float)(kf->n));
            kf->p      = kf->p + kf->q;
            float ref  = kf->p + kf->r;
            if (ref < 1e-6f) ref = 1e-6f;
            kf->k      = kf->p / ref;
            kf->x      = kf->x_prev + kf->k * (kf->z - kf->x_prev);
            kf->x_prev = kf->x;
            kf->p      = kf->p * (1.0f - kf->k);
            kf->z_prev = rssi_measure;
            kf->valid  = true;
            return kf->x;

        default:
            return 0;
    }
}

/* ============================================================= */
/*  Hàm nội bộ: phép toán ma trận                                */
/* ============================================================= */

static void mat_add(const float *A, const float *B, float *C, int n, int m) {
    int sz = n * m;
    for (int i = 0; i < sz; i++) C[i] = A[i] + B[i];
}

static void mat_sub(const float *A, const float *B, float *C, int n, int m) {
    int sz = n * m;
    for (int i = 0; i < sz; i++) C[i] = A[i] - B[i];
}

static void mat_mul(const float *A, const float *B, float *C, int n, int m, int q) {
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < q; j++) {
            float s = 0.0f;
            for (int k = 0; k < m; k++)
                s += A[i*m + k] * B[k*q + j];
            C[i*q + j] = s;
        }
    }
}

static void mat_T(const float *A, float *B, int rows, int cols) {
    for (int i = 0; i < rows; i++)
        for (int j = 0; j < cols; j++)
            B[j*rows + i] = A[i*cols + j];
}

static void mat_vec(const float *A, const float *x, float *y, int n, int m) {
    for (int i = 0; i < n; i++) {
        float s = 0.0f;
        for (int j = 0; j < m; j++)
            s += A[i*m + j] * x[j];
        y[i] = s;
    }
}

static int m44_inv2(const float a[2][2], float inv[2][2]) {
    float d = a[0][0] * a[1][1] - a[0][1] * a[1][0];
    if (d > -1e-10f && d < 1e-10f) return 0;
    float id    = 1.0f / d;
    inv[0][0]   =  a[1][1] * id;
    inv[0][1]   = -a[0][1] * id;
    inv[1][0]   = -a[1][0] * id;
    inv[1][1]   =  a[0][0] * id;
    return 1;
}

static void mat_symmetrize(float *P, int n) {
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++) {
            float avg = 0.5f * (P[i*n+j] + P[j*n+i]);
            P[i*n+j]  = avg;
            P[j*n+i]  = avg;
        }
}

/* ============================================================= */
/*  Build ma trận động theo dt                                    */
/*                                                                */
/*  State vector: x = [px, py, vx, vy]^T                         */
/*                                                                */
/*       | 1  0  dt  0 |                                          */
/*  A  = | 0  1  0  dt |                                          */
/*       | 0  0  1   0 |                                          */
/*       | 0  0  0   1 |                                          */
/*                                                                */
/*  Q mô hình "discrete white noise acceleration":                */
/*    Q = sa^2 * [dt^4/4, 0,      dt^3/2, 0     ]                */
/*               [0,      dt^4/4, 0,      dt^3/2]                */
/*               [dt^3/2, 0,      dt^2,   0     ]                */
/*               [0,      dt^3/2, 0,      dt^2  ]                */
/* ============================================================= */

static void build_A(float dt, float A[4][4]) {
    memset(A, 0, 16 * sizeof(float));
    A[0][0] = 1.0f;  A[0][2] = dt;
    A[1][1] = 1.0f;  A[1][3] = dt;
    A[2][2] = 1.0f;
    A[3][3] = 1.0f;
}

static void build_H(float H[2][4]) {
    memset(H, 0, 8 * sizeof(float));
    H[0][0] = 1.0f;
    H[1][1] = 1.0f;
}

static void build_Q(float dt, float sa, float Q[4][4]) {
    float d2 = dt * dt;
    float d3 = d2 * dt;
    float d4 = d3 * dt;
    float s2 = sa * sa;
    memset(Q, 0, 16 * sizeof(float));
    Q[0][0] = s2 * d4 / 4.0f;
    Q[1][1] = s2 * d4 / 4.0f;
    Q[2][2] = s2 * d2;
    Q[3][3] = s2 * d2;
    Q[0][2] = Q[2][0] = s2 * d3 / 2.0f;
    Q[1][3] = Q[3][1] = s2 * d3 / 2.0f;
}

static void build_R(float sb, float R[2][2]) {
    float s2 = sb * sb;
    memset(R, 0, 4 * sizeof(float));
    R[0][0] = s2;
    R[1][1] = s2;
}

/* ============================================================= */
/*  Kalman 2-D – API public                                       */
/* ============================================================= */

void kalman_init_2d(kalman_filter_2d_t *kf) {
    memset(kf, 0, sizeof(kalman_filter_2d_t));
    kf->current_state_2 = init;
    kf->n               = 0;
    kf->last_dt         = KF_DT;   /* giá trị mặc định khi chưa có lịch sử */
}

/**
 * Hàm reset nội bộ: đưa bộ lọc về trạng thái s1 nhưng GIỮ LẠI
 * H và R để không phải build lại toàn bộ.
 * Gọi khi dt vượt DT_MAX (mất tín hiệu quá lâu).
 */
static void kf2d_soft_reset(kalman_filter_2d_t *kf) {
    kf->n               = 0;
    kf->current_state_2 = s1;
    /* H và R giữ nguyên */
}

int8_t kalman_update_2d(kalman_filter_2d_t *kf,
                         location_t          in,
                         location_t         *out,
                         float               dt_s)
{
    /* ---- Bước 1: kiểm tra dt hợp lệ ---- */
    if (dt_s > KF_DT_MAX_S) {
        /*
         * Mất tín hiệu quá lâu → vị trí predict sẽ sai xa.
         * Soft-reset: coi như bắt đầu lại nhưng giữ R, H.
         */
        kf2d_soft_reset(kf);
        out->x = in.x;
        out->y = in.y;
        return -1;
    }

    /* Clamp dt tối thiểu để tránh ma trận gần singular */
    if (dt_s < KF_DT_MIN_S) dt_s = KF_DT_MIN_S;
    kf->last_dt = dt_s;

    /* ---- Bước 2: state machine ---- */
    switch (kf->current_state_2) {

        /* ---- INIT: build H, R một lần duy nhất ---- */
        case init:
            build_H(kf->h);
            build_R(KF_SIGMA_BLE, kf->r);
            kf->n               = 0;
            kf->current_state_2 = s1;
            out->x = 0.0f;
            out->y = 0.0f;
            return 0;

        /* ---- S1: khởi tạo state vector, P ---- */
        case s1: {
            kf->n++;
            kf->z[0] = in.x;  kf->z[1] = in.y;
            kf->x[0] = in.x;  kf->x[1] = in.y;
            kf->x[2] = 0.0f;  kf->x[3] = 0.0f;
            kf->z_mean[0] = in.x;
            kf->z_mean[1] = in.y;

            float sp = KF_SIGMA_BLE * KF_SIGMA_BLE;
            memset(kf->p, 0, sizeof(kf->p));
            kf->p[0][0] = sp;
            kf->p[1][1] = sp;
            kf->p[2][2] = 100.0f;   /* vận tốc ban đầu rất không chắc */
            kf->p[3][3] = 100.0f;

            kf->z_prev[0] = in.x;  kf->z_prev[1] = in.y;
            memcpy(kf->x_prev, kf->x, sizeof(kf->x));

            /* Build A, Q với dt hiện tại để sẵn sàng cho bước sau */
            build_A(dt_s, kf->a);
            build_Q(dt_s, KF_SIGMA_ACC, kf->q);

            kf->current_state_2 = s2;
            out->x = kf->x[0];
            out->y = kf->x[1];
            return 0;
        }

        /* ---- S2: ước lượng vận tốc ban đầu từ 2 điểm ---- */
        case s2: {
            kf->n++;
            kf->z[0] = in.x;  kf->z[1] = in.y;
            kf->z_mean[0] += (in.x - kf->z_mean[0]) * 0.5f;
            kf->z_mean[1] += (in.y - kf->z_mean[1]) * 0.5f;

            /* Ước lượng vận tốc bằng sai phân hữu hạn có dt thực */
            kf->x[0] = in.x;
            kf->x[1] = in.y;
            kf->x[2] = (dt_s > KF_DT_MIN_S) ? (in.x - kf->z_prev[0]) / dt_s : 0.0f;
            kf->x[3] = (dt_s > KF_DT_MIN_S) ? (in.y - kf->z_prev[1]) / dt_s : 0.0f;

            kf->z_prev[0] = in.x;  kf->z_prev[1] = in.y;
            memcpy(kf->x_prev, kf->x, sizeof(kf->x));

            /* Rebuild A, Q với dt thực tế */
            build_A(dt_s, kf->a);
            build_Q(dt_s, KF_SIGMA_ACC, kf->q);

            kf->current_state_2 = s3;
            out->x = kf->x[0];
            out->y = kf->x[1];
            return 0;
        }

        /* ---- S3: Kalman predict + update chính thức ---- */
        case s3: {
            kf->n++;
            kf->z[0] = in.x;  kf->z[1] = in.y;
            kf->z_mean[0] += (in.x - kf->z_mean[0]) / (float)(kf->n);
            kf->z_mean[1] += (in.y - kf->z_mean[1]) / (float)(kf->n);

            /* ----- Rebuild A và Q với dt thực tế của frame này ----- */
            build_A(dt_s, kf->a);
            build_Q(dt_s, KF_SIGMA_ACC, kf->q);

            /* ----- PREDICT ----- */
            float AT[4][4];
            mat_T(&kf->a[0][0], &AT[0][0], 4, 4);

            /* xp = A * x_prev */
            float xp[4];
            mat_vec(&kf->a[0][0], kf->x_prev, xp, 4, 4);

            /* Pp = A * P * A^T + Q */
            float Am[4][4], Pm[4][4], Pp[4][4];
            mat_mul(&kf->a[0][0], &kf->p[0][0], &Am[0][0], 4, 4, 4);
            mat_mul(&Am[0][0],    &AT[0][0],     &Pm[0][0], 4, 4, 4);
            mat_add(&Pm[0][0], &kf->q[0][0], &Pp[0][0], 4, 4);

            /* ----- UPDATE ----- */
            float HT[4][2];
            mat_T(&kf->h[0][0], &HT[0][0], 2, 4);

            /* S = H * Pp * H^T + R */
            float HPp[2][4], tempS[2][2], S[2][2], Si[2][2];
            mat_mul(&kf->h[0][0], &Pp[0][0], &HPp[0][0],  2, 4, 4);
            mat_mul(&HPp[0][0],   &HT[0][0], &tempS[0][0], 2, 4, 2);
            mat_add(&tempS[0][0], &kf->r[0][0], &S[0][0],  2, 2);

            if (!m44_inv2(S, Si)) {
                /* S suy biến: giữ predict, không update đo */
                memcpy(kf->x, xp, sizeof(xp));
                memcpy(kf->x_prev, kf->x, sizeof(kf->x));
                out->x = kf->x[0];
                out->y = kf->x[1];
                return 0;
            }

            /* K = Pp * H^T * S^-1 */
            float PpHT[4][2];
            mat_mul(&Pp[0][0],    &HT[0][0],    &PpHT[0][0],   4, 4, 2);
            mat_mul(&PpHT[0][0],  &Si[0][0],    &kf->k[0][0],  4, 2, 2);

            /* Innovation: inn = z - H*xp */
            float Hxp[2] = {0.0f, 0.0f};
            mat_vec(&kf->h[0][0], xp, Hxp, 2, 4);
            float inn[2] = { in.x - Hxp[0], in.y - Hxp[1] };

            /* x = xp + K * inn */
            float Ki[4] = {0.0f};
            mat_vec(&kf->k[0][0], inn, Ki, 4, 2);
            for (int i = 0; i < 4; i++) kf->x[i] = xp[i] + Ki[i];

            /* P = (I - K*H) * Pp  →  P = Pp - K*H*Pp */
            float KH[4][4], KHPp[4][4];
            mat_mul(&kf->k[0][0], &kf->h[0][0], &KH[0][0],   4, 2, 4);
            mat_mul(&KH[0][0],    &Pp[0][0],     &KHPp[0][0], 4, 4, 4);
            mat_sub(&Pp[0][0], &KHPp[0][0], &kf->p[0][0], 4, 4);
            mat_symmetrize(&kf->p[0][0], 4);

            memcpy(kf->x_prev,  kf->x,   sizeof(kf->x));
            kf->z_prev[0] = in.x;
            kf->z_prev[1] = in.y;
            out->x = kf->x[0];
            out->y = kf->x[1];
            return 0;
        }

        default:
            out->x = 0.0f;
            out->y = 0.0f;
            return -1;
    }
}