#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/regulator.h>

#include "Fusion/Fusion.h"
#include "ble.h"
#include "footpod_algo_types.h"
#include "footpod_algo.h"

LOG_MODULE_REGISTER(FOOTPOD, LOG_LEVEL_DBG);

#define OUTPUT_MODE_3D 0
#define SAMPLE_RATE_HZ 100.0f

static const struct device *imu = DEVICE_DT_GET(DT_ALIAS(imu0));
static const struct device *imu_vdd = DEVICE_DT_GET(DT_NODELABEL(imu_vdd));

int main(void)
{
    int ret;

    if (!device_is_ready(imu_vdd))
    {
        LOG_ERR("LDO1 not ready!");
        return -1;
    }

    ret = regulator_enable(imu_vdd);
    if (ret < 0 && ret != -EALREADY)
    {
        LOG_ERR("Failed to enable LDO1: %d", ret);
        return ret;
    }

    k_msleep(20);

    ret = device_init(imu);
    if (ret < 0)
    {
        LOG_ERR("IMU device_init failed: %d", ret);
        return ret;
    }

    if (!device_is_ready(imu))
    {
        LOG_ERR("IMU device not ready after init!");
        return -1;
    }

    LOG_INF("IMU init successful!");

    if (ble_init() < 0)
    {
        LOG_WRN("BLE init failed, continuing without BLE");
    }

    struct sensor_value accel[3];
    struct sensor_value gyro[3];

    footpod_algo_config_t config = footpod_algo_default_config();
    footpod_algo_t ctx;
    int64_t last_time_ms = k_uptime_get();
    footpod_algo_init(&ctx, &config, last_time_ms);

    while (1)
    {
        ret = sensor_sample_fetch(imu);
        if (ret < 0)
        {
            LOG_ERR("Fetch error: %d", ret);
            return ret;
        }

        ret = sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, accel);
        if (ret < 0)
        {
            LOG_ERR("Accel get error: %d", ret);
            return ret;
        }

        ret = sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, gyro);
        if (ret < 0)
        {
            LOG_ERR("Gyro get error: %d", ret);
            return ret;
        }

        int64_t now = k_uptime_get();
        float dt = (float)(now - last_time_ms) / 1000.0f;
        last_time_ms = now;
        if (dt <= 0.0f || dt > 0.5f)
        {
            dt = 1.0f / SAMPLE_RATE_HZ;
        }

        float ax_ms2 = (float)accel[0].val1 + (float)accel[0].val2 / 1000000.0f;
        float ay_ms2 = (float)accel[1].val1 + (float)accel[1].val2 / 1000000.0f;
        float az_ms2 = (float)accel[2].val1 + (float)accel[2].val2 / 1000000.0f;

        footpod_input_t input = {
            .dt_s = dt,
            .ax_ms2 = ax_ms2,
            .ay_ms2 = ay_ms2,
            .az_ms2 = az_ms2,
            .gx_rad_s = (float)gyro[0].val1 + (float)gyro[0].val2 / 1000000.0f,
            .gy_rad_s = (float)gyro[1].val1 + (float)gyro[1].val2 / 1000000.0f,
            .gz_rad_s = (float)gyro[2].val1 + (float)gyro[2].val2 / 1000000.0f,
            .now_ms = now,
        };

        footpod_output_t output;
        footpod_algo_update(&ctx, &input, &output);

        if (output.step_committed)
        {
#if !OUTPUT_MODE_3D
            LOG_INF("Step #%u: len=%.2f m, v=%.2f m/s, cad=%u SPM, dist=%.2f m",
                    output.steps, (double)output.last_step_len_m, (double)output.last_speed_ms,
                    output.cadence_spm, (double)output.total_dist_m);
#endif
        }

#if OUTPUT_MODE_3D
        const FusionEuler euler = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&ctx.ahrs));
        printk("Orientation: %.2f, %.2f, %.2f\n",
               (double)euler.angle.yaw,
               (double)euler.angle.pitch,
               (double)euler.angle.roll);
#else
        int64_t ax_u = (int64_t)accel[0].val1 * 1000000LL + accel[0].val2;
        int64_t ay_u = (int64_t)accel[1].val1 * 1000000LL + accel[1].val2;
        int64_t az_u = (int64_t)accel[2].val1 * 1000000LL + accel[2].val2;
        int64_t gx_u = (int64_t)gyro[0].val1 * 1000000LL + gyro[0].val2;
        int64_t gy_u = (int64_t)gyro[1].val1 * 1000000LL + gyro[1].val2;
        int64_t gz_u = (int64_t)gyro[2].val1 * 1000000LL + gyro[2].val2;
        printk("%lld %lld %lld %lld %lld %lld %u\n",
               ax_u, ay_u, az_u, gx_u, gy_u, gz_u, output.steps);
#endif

        ble_update_rsc(&output, now);
        ble_update_earth(&output, now);
        ble_update_raw_imu(ax_ms2, ay_ms2, az_ms2, &output, now);

        k_msleep(10);
    }
}
