#include "footpod_algo.h"

#include <math.h>
#include <string.h>

#define G_TO_MS2 9.80665f
#define RAD_TO_DEG 57.2957795f
#define SAMPLE_RATE_HZ 100.0f

footpod_algo_config_t footpod_algo_default_config(void)
{
    const footpod_algo_config_t config = {
        .gyro_thresh_dps = 25.0f,
        .accel_thresh_g = 0.20f,
        .confirm_samples = 5,
        .min_step_time_ms = 250,
        .min_step_len_m = 0.15f,
        .max_step_len_m = 3.0f,
        .speed_hold_ms = 2500,
    };

    return config;
}

void footpod_algo_reset(footpod_algo_t *ctx, int64_t now_ms)
{
    footpod_algo_config_t saved_cfg = ctx->cfg;
    memset(ctx, 0, sizeof(*ctx));
    ctx->cfg = saved_cfg;

    FusionBiasInitialise(&ctx->bias);
    const FusionBiasSettings bias_settings = {
        .sampleRate = SAMPLE_RATE_HZ,
        .stationaryThreshold = 3.0f,
        .stationaryPeriod = 0.5f,
    };
    FusionBiasSetSettings(&ctx->bias, &bias_settings);

    FusionAhrsInitialise(&ctx->ahrs);
    const FusionAhrsSettings ahrs_settings = {
        .sampleRate = SAMPLE_RATE_HZ,
        .convention = FusionConventionNwu,
        .gain = 0.5f,
        .gyroscopeRange = 2000.0f,
        .accelerationRejection = 10.0f,
        .magneticRejection = 0.0f,
        .rejectionTimeout = 2.0f,
    };
    FusionAhrsSetSettings(&ctx->ahrs, &ahrs_settings);

    ctx->is_stationary = true;
    ctx->last_step_ms = now_ms;
}

void footpod_algo_init(footpod_algo_t *ctx, const footpod_algo_config_t *cfg, int64_t now_ms)
{
    ctx->cfg = cfg ? *cfg : footpod_algo_default_config();
    footpod_algo_reset(ctx, now_ms);
}

void footpod_algo_update(footpod_algo_t *ctx, const footpod_input_t *in, footpod_output_t *out)
{
    memset(out, 0, sizeof(*out));

    float dt = (in->dt_s > 0.0f && in->dt_s <= 0.5f) ? in->dt_s : (1.0f / SAMPLE_RATE_HZ);

    FusionVector accelerometer = {{
        in->ax_ms2 / G_TO_MS2,
        in->ay_ms2 / G_TO_MS2,
        in->az_ms2 / G_TO_MS2,
    }};

    FusionVector gyroscope = {{
        in->gx_rad_s * RAD_TO_DEG,
        in->gy_rad_s * RAD_TO_DEG,
        in->gz_rad_s * RAD_TO_DEG,
    }};

    gyroscope = FusionBiasUpdate(&ctx->bias, gyroscope);
    FusionAhrsSetSamplePeriod(&ctx->ahrs, dt);
    FusionAhrsUpdateNoMagnetometer(&ctx->ahrs, gyroscope, accelerometer);

    FusionVector earth_accel_g = FusionAhrsGetEarthAcceleration(&ctx->ahrs);
    float eax = earth_accel_g.axis.x * G_TO_MS2;
    float eay = earth_accel_g.axis.y * G_TO_MS2;
    float eaz = earth_accel_g.axis.z * G_TO_MS2;

    float gyro_norm = sqrtf(gyroscope.axis.x * gyroscope.axis.x +
                            gyroscope.axis.y * gyroscope.axis.y +
                            gyroscope.axis.z * gyroscope.axis.z);

    float acc_norm_g = sqrtf(accelerometer.axis.x * accelerometer.axis.x +
                             accelerometer.axis.y * accelerometer.axis.y +
                             accelerometer.axis.z * accelerometer.axis.z);

    bool sample_stationary = (gyro_norm < ctx->cfg.gyro_thresh_dps) &&
                             (fabsf(acc_norm_g - 1.0f) < ctx->cfg.accel_thresh_g);

    if (sample_stationary)
    {
        if (ctx->zupt_count < ctx->cfg.confirm_samples)
        {
            ctx->zupt_count++;
        }
    }
    else
    {
        ctx->zupt_count = 0;
    }

    if (ctx->zupt_count >= ctx->cfg.confirm_samples)
    {
        if (!ctx->is_stationary)
        {
            int64_t step_duration_ms = in->now_ms - ctx->last_step_ms;
            float step_len = sqrtf(ctx->px * ctx->px + ctx->py * ctx->py);

            if (step_duration_ms >= ctx->cfg.min_step_time_ms &&
                step_len > ctx->cfg.min_step_len_m && step_len < ctx->cfg.max_step_len_m)
            {
                ctx->steps++;
                out->step_committed = true;
                ctx->last_step_ms = in->now_ms;
                ctx->last_step_len_m = step_len;
                ctx->total_dist_m += step_len;
                float step_duration_s = (float)step_duration_ms / 1000.0f;
                ctx->last_speed_ms = step_len / step_duration_s;

                float cadence = (60.0f / step_duration_s) * 2.0f;
                if (cadence > 255.0f)
                {
                    cadence = 255.0f;
                }
                ctx->last_cadence_spm = (uint8_t)cadence;
            }
            else
            {
                ctx->last_step_ms = in->now_ms;
            }
            ctx->px = 0.0f;
            ctx->py = 0.0f;
        }
        ctx->vx = 0.0f;
        ctx->vy = 0.0f;
        ctx->vz = 0.0f;
        ctx->is_stationary = true;
    }
    else
    {
        ctx->is_stationary = false;
        ctx->vx += eax * dt;
        ctx->vy += eay * dt;
        ctx->vz += eaz * dt;
        ctx->px += ctx->vx * dt;
        ctx->py += ctx->vy * dt;
    }

    if (ctx->is_stationary && ((uint64_t)(in->now_ms - ctx->last_step_ms) > ctx->cfg.speed_hold_ms))
    {
        ctx->last_speed_ms = 0.0f;
        ctx->last_cadence_spm = 0;
    }

    out->is_stationary = ctx->is_stationary;
    out->steps = ctx->steps;
    out->vx = ctx->vx;
    out->vy = ctx->vy;
    out->vz = ctx->vz;
    out->eax_g = earth_accel_g.axis.x;
    out->eay_g = earth_accel_g.axis.y;
    out->eaz_g = earth_accel_g.axis.z;
    out->gyro_dps[0] = gyroscope.axis.x;
    out->gyro_dps[1] = gyroscope.axis.y;
    out->gyro_dps[2] = gyroscope.axis.z;
    out->last_step_len_m = ctx->last_step_len_m;
    out->last_speed_ms = ctx->last_speed_ms;
    out->cadence_spm = ctx->last_cadence_spm;
    out->total_dist_m = ctx->total_dist_m;
    (void)eaz;
}