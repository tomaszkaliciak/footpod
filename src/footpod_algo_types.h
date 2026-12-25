#ifndef FOOTPOD_ALGO_TYPES_H
#define FOOTPOD_ALGO_TYPES_H

#include <stdbool.h>
#include <stdint.h>
#include "Fusion/Fusion.h"

typedef struct {
    float dt_s;
    float ax_ms2, ay_ms2, az_ms2;
    float gx_rad_s, gy_rad_s, gz_rad_s;
    int64_t now_ms;
} footpod_input_t;

typedef struct {
    bool is_stationary;
    bool step_committed;
    uint32_t steps;
    float vx, vy, vz;
    float eax_g, eay_g, eaz_g;
    float gyro_dps[3];
    float last_step_len_m;
    float last_speed_ms;
    uint8_t cadence_spm;
    float total_dist_m;
} footpod_output_t;

typedef struct {
    float gyro_thresh_dps;
    float accel_thresh_g;
    int confirm_samples;
    int64_t min_step_time_ms;
    float min_step_len_m;
    float max_step_len_m;
    uint32_t speed_hold_ms;
} footpod_algo_config_t;

typedef struct {
    footpod_algo_config_t cfg;

    FusionBias bias;
    FusionAhrs ahrs;

    uint32_t steps;
    int zupt_count;
    bool is_stationary;
    int64_t last_step_ms;

    float vx;
    float vy;
    float vz;
    float px;
    float py;

    float last_step_len_m;
    float last_speed_ms;
    uint8_t last_cadence_spm;
    float total_dist_m;
} footpod_algo_t;

#endif /* FOOTPOD_ALGO_TYPES_H */