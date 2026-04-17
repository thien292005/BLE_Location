#include "dis_compensation.h"

static void compensation (compensation_t *c, radius_t *r, float d_12, float d_13, float d_23){
    c -> c_12 = d_12 - (r -> r_1) - (r -> r_2);
    c -> c_13 = d_13 - (r -> r_1) - (r -> r_3);
    c -> c_23 = d_23 - (r -> r_2) - (r -> r_3);
}

static void no_common_point (compensation_t *c, radius_t *r, float d_12, float d_13, float d_23){
    float old_r1 = r -> r_1;
    float old_r2 = r -> r_2;
    float old_r3 = r -> r_3;
    r -> r_1 = old_r1 + ((c -> c_12) * old_r1) / (old_r1 + old_r2) + ((c -> c_13) * old_r1) / (old_r1 + old_r3);
    r -> r_2 = old_r2 + ((c -> c_12) * old_r2) / (old_r1 + old_r2) + ((c -> c_23) * old_r2) / (old_r2 + old_r3);
    r -> r_3 = old_r3 + ((c -> c_13) * old_r3) / (old_r1 + old_r3) + ((c -> c_23) * old_r3) / (old_r2 + old_r3);
}

static void no_common_point_cover_by_r (compensation_t *c, radius_t *r, float d_12, float d_13, float d_23){
    float old_r1 = r -> r_1;
    float old_r2 = r -> r_2;
    float old_r3 = r -> r_3;

    if ((old_r3 > old_r1) && (old_r3 > old_r2)){
        float f_13 = (r -> r_3) - d_13 -(r -> r_1);
        float f_23 = (r -> r_3) - d_23 -(r -> r_2);
        r -> r_1 = old_r1 + ((c -> c_12) * old_r1) / (old_r1 + old_r2) + (f_13 * old_r1) / (old_r1 + old_r3);
        r -> r_2 = old_r2 + ((c -> c_12) * old_r2) / (old_r1 + old_r2) + (f_23 * old_r2) / (old_r2 + old_r3);
        r -> r_3 = old_r3 - (f_13 * old_r3) / (old_r1 + old_r3) - (f_23 * old_r3) / (old_r2 + old_r3);
    }
    else if ((old_r1 > old_r3) && (old_r1 > old_r2)){
        float f_13 = (r -> r_1) - d_13 -(r -> r_3);
        float f_12 = (r -> r_1) - d_12 -(r -> r_2);
        r -> r_1 = old_r1 - (f_12 * old_r1) / (old_r1 + old_r2) - (f_13 * old_r1) / (old_r1 + old_r3);
        r -> r_2 = old_r2 + (f_12 * old_r2) / (old_r1 + old_r2) + ((c -> c_23) * old_r2) / (old_r2 + old_r3);
        r -> r_3 = old_r3 + (f_13 * old_r3) / (old_r1 + old_r3) + ((c -> c_23) * old_r3) / (old_r2 + old_r3);
    }
    else {
        float f_23 = (r -> r_2) - d_23 -(r -> r_3);
        float f_12 = (r -> r_2) - d_12 -(r -> r_1);
        r -> r_1 = old_r1 + (f_12 * old_r1) / (old_r1 + old_r2) + ((c -> c_13) * old_r1) / (old_r1 + old_r3);
        r -> r_2 = old_r2 - (f_12 * old_r2) / (old_r1 + old_r2) - (f_23 * old_r2) / (old_r2 + old_r3);
        r -> r_3 = old_r3 + ((c -> c_13)* old_r3) / (old_r1 + old_r3) + (f_23 * old_r3) / (old_r2 + old_r3);
    }

}

static void two_common_point (compensation_t *c, radius_t *r, float d_12, float d_13, float d_23){
    float old_r1 = r -> r_1;
    float old_r2 = r -> r_2;
    float old_r3 = r -> r_3;

    if ((old_r1 + old_r2 >= d_12) && (old_r1 + old_r3 <= d_13) && (old_r2 + old_r3 <= d_23)){
        r -> r_1 = old_r1 + ((c -> c_13) * old_r1) / (old_r1 + old_r3);
        r -> r_2 = old_r2 + ((c -> c_23) * old_r2) / (old_r2 + old_r3);
        r -> r_3 = old_r3 + ((c -> c_13) * old_r3) / (old_r1 + old_r3) + ((c -> c_23) * old_r3) / (old_r2 + old_r3); 
    } 
    else if ((old_r1 + old_r3 >= d_13) && (old_r1 + old_r2 <= d_12) && (old_r2 + old_r3 <= d_23)){
        r -> r_1 = old_r1 + ((c -> c_12) * old_r1) / (old_r1 + old_r2);
        r -> r_2 = old_r2 + ((c -> c_12) * old_r2) / (old_r1 + old_r2) + ((c -> c_23) * old_r2) / (old_r2 + old_r3);
        r -> r_3 = old_r3 + ((c -> c_23) * old_r3) / (old_r2 + old_r3); 
    }
    else {
        r -> r_1 = old_r1 + ((c -> c_12) * old_r1) / (old_r1 + old_r2) + ((c -> c_13) * old_r1) / (old_r1 + old_r3);
        r -> r_2 = old_r2 + ((c -> c_12) * old_r2) / (old_r1 + old_r2);
        r -> r_3 = old_r3 + ((c -> c_13) * old_r3) / (old_r1 + old_r3);     
    }
}

static void four_common_point (compensation_t *c, radius_t *r,float d_12, float d_13, float d_23) {
    float old_r1 = r -> r_1;
    float old_r2 = r -> r_2;
    float old_r3 = r -> r_3;

    if ((old_r1 + old_r2 >= d_12) && (old_r1 + old_r3 >= d_13) && (old_r2 + old_r3 <= d_23)){
        r -> r_2 = old_r2 + ((c -> c_23) * old_r2) / (old_r2 + old_r3);
        r -> r_3 = old_r3 + ((c -> c_23) * old_r3) / (old_r2 + old_r3);    
    }
    else if ((old_r1 + old_r2 >= d_12) && (old_r2 + old_r3 >= d_23) && (old_r1 + old_r3 <= d_13)){
        r -> r_1 = old_r1 + ((c -> c_13) * old_r1) / (old_r1 + old_r3);
        r -> r_3 = old_r3 + ((c -> c_13) * old_r3) / (old_r1 + old_r3);
    }
    else {
        r -> r_1 = old_r1 + ((c -> c_12) * old_r1) / (old_r1 + old_r2);
        r -> r_2 = old_r2 + ((c -> c_12) * old_r2) / (old_r1 + old_r2);
    }
}

int8_t check_case (compensation_t *c, radius_t *r, float d_12, float d_13, float d_23){
    compensation (c, r, d_12, d_13, d_23);
    float r1 = r->r_1;
    float r2 = r->r_2;
    float r3 = r->r_3;
    int8_t cut_count = 0;

    if (r1 < 0.00001f || r2 < 0.00001f || r3 < 0.00001f) return -1;

    if ((r3 > d_13 + r1 && r3 > d_23 + r2) || (r1 > d_13 + r3 && r1 > d_12 + r2) || (r2 > d_12 + r1 && r2 > d_23 + r3)){
         no_common_point_cover_by_r (c, r, d_12, d_13, d_23);
        return 1;
    }

    if (r1 + r2 >= d_12) cut_count++;
    if (r1 + r3 >= d_13) cut_count++;
    if (r2 + r3 >= d_23) cut_count++;

    if (cut_count == 3) return 0;
    else if (cut_count == 2) {
        four_common_point(c, r, d_12, d_13, d_23);
        return 1;
    } 
    else if (cut_count == 1){
        two_common_point(c, r, d_12, d_13, d_23);
        return 1;
    }
    else if (cut_count == 0) { 
        no_common_point(c, r, d_12, d_13, d_23);
        return 1;
    }
    else return -1;
}