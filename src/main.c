#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/regulator.h>

#if defined(CONFIG_BT)
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/hci.h>
#endif /* CONFIG_BT */

#include "Fusion/Fusion.h"
#include "footpod_algo_types.h"
#include "footpod_algo.h"

LOG_MODULE_REGISTER(FOOTPOD, LOG_LEVEL_DBG);

#define OUTPUT_MODE_3D 0

#define SAMPLE_RATE_HZ 100.0f

#if defined(CONFIG_BT)

static uint8_t footpod_data[10];
static uint8_t rsc_feature_data[2] = {0x03, 0x00};

static ssize_t footpod_read(
    struct bt_conn *conn,
    const struct bt_gatt_attr *attr,
    void *buf,
    uint16_t len,
    uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset, footpod_data, sizeof(footpod_data));
}

static ssize_t rsc_feature_read(
    struct bt_conn *conn,
    const struct bt_gatt_attr *attr,
    void *buf,
    uint16_t len,
    uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset, rsc_feature_data, sizeof(rsc_feature_data));
}

static void footpod_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    ARG_UNUSED(attr);
    ARG_UNUSED(value);
}

static const struct bt_uuid_16 bt_uuid_fps_service = BT_UUID_INIT_16(0x1814);
static const struct bt_uuid_16 bt_uuid_rsc_measurement = BT_UUID_INIT_16(0x2A53);
static const struct bt_uuid_16 bt_uuid_rsc_feature = BT_UUID_INIT_16(0x2A54);

BT_GATT_SERVICE_DEFINE(
    footpod_svc,
    BT_GATT_PRIMARY_SERVICE(&bt_uuid_fps_service.uuid),
    BT_GATT_CHARACTERISTIC(
        &bt_uuid_rsc_measurement.uuid,
        BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_READ, footpod_read, NULL, footpod_data),
    BT_GATT_CCC(footpod_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
    BT_GATT_CHARACTERISTIC(
        &bt_uuid_rsc_feature.uuid,
        BT_GATT_CHRC_READ,
        BT_GATT_PERM_READ,
        rsc_feature_read, NULL, rsc_feature_data),);

static const struct bt_uuid_128 imu_svc_uuid = BT_UUID_INIT_128(
    BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x1234, 0x1234, 0x123456789012));
static const struct bt_uuid_128 imu_char_uuid = BT_UUID_INIT_128(
    BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x1234, 0x1234, 0x123456789013));

static int16_t earth_data[6];
static int16_t gyro_data[6];

static ssize_t imu_read(
    struct bt_conn *conn,
    const struct bt_gatt_attr *attr,
    void *buf,
    uint16_t len,
    uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset, earth_data, sizeof(earth_data));
}

static void imu_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    ARG_UNUSED(attr);
    ARG_UNUSED(value);
}

BT_GATT_SERVICE_DEFINE(
    imu_svc,
    BT_GATT_PRIMARY_SERVICE(&imu_svc_uuid.uuid),
    BT_GATT_CHARACTERISTIC(&imu_char_uuid.uuid,
        BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_READ,
        imu_read,
        NULL,
        earth_data),
    BT_GATT_CCC(imu_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),);

static int start_advertising(void)
{
    static const uint8_t ad_flags[] = {BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR};
    static const uint8_t ad_uuid16[] = {0x14, 0x18};

    static const struct bt_data ad[] = {
        BT_DATA(BT_DATA_FLAGS, ad_flags, ARRAY_SIZE(ad_flags)),
        BT_DATA(BT_DATA_UUID16_ALL, ad_uuid16, ARRAY_SIZE(ad_uuid16)),
        BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
    };
    const struct bt_le_adv_param *param = BT_LE_ADV_PARAM(
        BT_LE_ADV_OPT_CONN | BT_LE_ADV_OPT_USE_IDENTITY,
        BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2, NULL);

    int err = bt_le_adv_start(param, ad, ARRAY_SIZE(ad), NULL, 0);
    if (err)
    {
        LOG_ERR("Advertising failed to start: %d", err);
        return err;
    }
    return 0;
}

static void disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
    ARG_UNUSED(conn);
    LOG_INF("BLE disconnected (reason 0x%02x), restarting advertising", reason);
    start_advertising();
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .disconnected = disconnected_cb,
};

static int ble_init(void)
{
    const struct device *bt_power = DEVICE_DT_GET(DT_NODELABEL(gpio1));
    int err;

    if (!device_is_ready(bt_power))
    {
        LOG_ERR("GPIO1 device not ready!");
        return -ENODEV;
    }

    err = gpio_pin_configure(bt_power, 12, GPIO_OUTPUT_ACTIVE | GPIO_ACTIVE_HIGH);
    if (err < 0)
    {
        LOG_ERR("Failed to configure GPIO1_12 (power_en): %d", err);
        return err;
    }

    k_msleep(10);

    err = bt_enable(NULL);
    if (err)
    {
        LOG_ERR("Bluetooth init failed: %d", err);
        return err;
    }

    LOG_INF("Bluetooth initialized");
    return start_advertising();
}
#endif /* CONFIG_BT */

static const struct device *imu = DEVICE_DT_GET(DT_ALIAS(imu0));
static const struct device *imu_vdd = DEVICE_DT_GET(DT_NODELABEL(imu_vdd));

static int16_t clamp_i16(float v)
{
    if (v > 32767.0f) {
        return 32767;
    }
    if (v < -32768.0f) {
        return -32768;
    }
    return (int16_t)v;
}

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

    LOG_INF("IMU init successfull!");

#if defined(CONFIG_BT)
    if (ble_init() < 0)
    {
        LOG_WRN("BLE init failed, continuing without BLE");
    }
#endif

    struct sensor_value accel[3];
    struct sensor_value gyro[3];

    footpod_algo_config_t config = footpod_algo_default_config();
    footpod_algo_t ctx;
    int64_t last_time_ms = k_uptime_get();
    footpod_algo_init(&ctx, &config, last_time_ms);

#if defined(CONFIG_BT)
    int64_t last_notify_ms = 0;
    int64_t last_imu_notify_ms = 0;
#endif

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

#if defined(CONFIG_BT)
        footpod_data[0] = 0x03;
        sys_put_le16((uint16_t)(output.last_speed_ms * 256.0f), &footpod_data[1]);
        footpod_data[3] = output.cadence_spm;
        sys_put_le16((uint16_t)(output.last_step_len_m * 100.0f), &footpod_data[4]);
        sys_put_le32((uint32_t)(output.total_dist_m * 10.0f), &footpod_data[6]);

        if (now - last_notify_ms >= 500)
        {
            bt_gatt_notify(NULL, &footpod_svc.attrs[2], footpod_data, sizeof(footpod_data));
            last_notify_ms = now;
        }

        if (now - last_imu_notify_ms >= 100)
        {
            uint16_t zupt_flag = output.is_stationary ? 1u : 0u;

            earth_data[0] = clamp_i16(output.eax_g * 1000.0f);
            earth_data[1] = clamp_i16(output.eay_g * 1000.0f);
            earth_data[2] = clamp_i16(output.eaz_g * 1000.0f);
            earth_data[3] = clamp_i16(output.vx * 1000.0f);
            earth_data[4] = clamp_i16(output.vy * 1000.0f);
            earth_data[5] = (int16_t)(0x10u | zupt_flag);
            (void)bt_gatt_notify(NULL, &imu_svc.attrs[2], earth_data, sizeof(earth_data));

            gyro_data[0] = clamp_i16(output.gyro_dps[0] * 10.0f);
            gyro_data[1] = clamp_i16(output.gyro_dps[1] * 10.0f);
            gyro_data[2] = clamp_i16(output.gyro_dps[2] * 10.0f);
            gyro_data[3] = clamp_i16(output.eaz_g * 1000.0f);
            gyro_data[4] = clamp_i16(output.vy * 1000.0f);
            gyro_data[5] = (int16_t)(0x20u | zupt_flag);
            (void)bt_gatt_notify(NULL, &imu_svc.attrs[2], gyro_data, sizeof(gyro_data));

            last_imu_notify_ms = now;
        }
#endif /* CONFIG_BT */
        k_msleep(10);
    }
}