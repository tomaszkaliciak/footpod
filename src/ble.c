#include "ble.h"

#define CONFIG_FOOTPOD_RAW_IMU_BLE 1
#define CONFIG_FOOTPOD_EARTH_BLE 0

#if defined(CONFIG_BT)

#include <stdbool.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/hci.h>

LOG_MODULE_REGISTER(FOOTPOD_BLE, LOG_LEVEL_INF);

#define DEG_TO_RAD 0.017453292519943295f
#define RSC_NOTIFY_INTERVAL_MS 500
#define EARTH_NOTIFY_INTERVAL_MS 100

static int16_t clamp_i16(float v)
{
    if (v > 32767.0f)
    {
        return 32767;
    }
    if (v < -32768.0f)
    {
        return -32768;
    }
    return (int16_t)v;
}

static uint16_t clamp_u16(float v)
{
    if (v <= 0.0f)
    {
        return 0;
    }
    if (v >= 65535.0f)
    {
        return 65535;
    }
    return (uint16_t)v;
}

static uint32_t clamp_u32(float v)
{
    if (v <= 0.0f)
    {
        return 0;
    }
    if (v >= 4294967040.0f)
    {
        return UINT32_MAX;
    }
    return (uint32_t)v;
}

/* --- Running Speed and Cadence (RSC) service (0x1814) --- */

static uint8_t footpod_data[10];
static uint8_t rsc_feature_data[2] = {0x03, 0x00};
static bool rsc_notify_enabled;
static int64_t last_rsc_notify_ms;
static const struct bt_gatt_attr *rsc_meas_attr;

static const struct bt_uuid_16 bt_uuid_fps_service = BT_UUID_INIT_16(0x1814);
static const struct bt_uuid_16 bt_uuid_rsc_measurement = BT_UUID_INIT_16(0x2A53);
static const struct bt_uuid_16 bt_uuid_rsc_feature = BT_UUID_INIT_16(0x2A54);

static ssize_t footpod_read(struct bt_conn *conn,
                            const struct bt_gatt_attr *attr,
                            void *buf,
                            uint16_t len,
                            uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset,
                             footpod_data, sizeof(footpod_data));
}

static ssize_t rsc_feature_read(struct bt_conn *conn,
                                const struct bt_gatt_attr *attr,
                                void *buf,
                                uint16_t len,
                                uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset,
                             rsc_feature_data, sizeof(rsc_feature_data));
}

static void footpod_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    ARG_UNUSED(attr);
    rsc_notify_enabled = (value == BT_GATT_CCC_NOTIFY);
}

BT_GATT_SERVICE_DEFINE(
    footpod_svc,
    BT_GATT_PRIMARY_SERVICE(&bt_uuid_fps_service.uuid),
    BT_GATT_CHARACTERISTIC(&bt_uuid_rsc_measurement.uuid,
                           BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ,
                           footpod_read, NULL, footpod_data),
    BT_GATT_CCC(footpod_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
    BT_GATT_CHARACTERISTIC(&bt_uuid_rsc_feature.uuid,
                           BT_GATT_CHRC_READ,
                           BT_GATT_PERM_READ,
                           rsc_feature_read, NULL, rsc_feature_data), );

/* --- Optional Earth-frame IMU service --- */

#if defined(CONFIG_FOOTPOD_EARTH_BLE)
static const struct bt_uuid_128 imu_svc_uuid = BT_UUID_INIT_128(
    BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x1234, 0x1234, 0x123456789012));
static const struct bt_uuid_128 imu_char_uuid = BT_UUID_INIT_128(
    BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x1234, 0x1234, 0x123456789013));

static int16_t earth_data[6];
static int16_t gyro_data[6];
static bool earth_notify_enabled;
static int64_t last_earth_notify_ms;
static const struct bt_gatt_attr *earth_attr;

static ssize_t imu_read(struct bt_conn *conn,
                        const struct bt_gatt_attr *attr,
                        void *buf,
                        uint16_t len,
                        uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset,
                             earth_data, sizeof(earth_data));
}

static void imu_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    ARG_UNUSED(attr);
    earth_notify_enabled = (value == BT_GATT_CCC_NOTIFY);
}

BT_GATT_SERVICE_DEFINE(
    imu_svc,
    BT_GATT_PRIMARY_SERVICE(&imu_svc_uuid.uuid),
    BT_GATT_CHARACTERISTIC(&imu_char_uuid.uuid,
                           BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ,
                           imu_read, NULL, earth_data),
    BT_GATT_CCC(imu_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE), );
#endif /* CONFIG_FOOTPOD_EARTH_BLE */

/* --- Optional raw IMU streaming service --- */

#if defined(CONFIG_FOOTPOD_RAW_IMU_BLE)
static const struct bt_uuid_128 raw_imu_svc_uuid = BT_UUID_INIT_128(
    BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x1234, 0x1234, 0x123456789014));
static const struct bt_uuid_128 raw_imu_char_uuid = BT_UUID_INIT_128(
    BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x1234, 0x1234, 0x123456789015));

struct raw_imu_sample
{
    uint32_t timestamp_ms;
    int16_t ax, ay, az; /* m/s^2 * 100 */
    int16_t gx, gy, gz; /* rad/s * 100 (bias-corrected) */
    uint8_t step_flag;  /* 1 when a step was committed in this cycle */
} __packed;

static struct raw_imu_sample raw_imu_buf;
static bool raw_imu_notify_enabled;
static const struct bt_gatt_attr *raw_imu_attr;

static ssize_t raw_imu_read(struct bt_conn *conn,
                            const struct bt_gatt_attr *attr,
                            void *buf,
                            uint16_t len,
                            uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset,
                             &raw_imu_buf, sizeof(raw_imu_buf));
}

static void raw_imu_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    ARG_UNUSED(attr);
    raw_imu_notify_enabled = (value == BT_GATT_CCC_NOTIFY);
}

BT_GATT_SERVICE_DEFINE(
    raw_imu_svc,
    BT_GATT_PRIMARY_SERVICE(&raw_imu_svc_uuid.uuid),
    BT_GATT_CHARACTERISTIC(&raw_imu_char_uuid.uuid,
                           BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ,
                           raw_imu_read, NULL, &raw_imu_buf),
    BT_GATT_CCC(raw_imu_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE), );
#endif /* CONFIG_FOOTPOD_RAW_IMU_BLE */

/* --- Advertising and connection management --- */

static int start_advertising(void)
{
    static const uint8_t ad_flags[] = {BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR};
    static const uint8_t ad_uuid16[] = {0x14, 0x18};

    static const struct bt_data ad[] = {
        BT_DATA(BT_DATA_FLAGS, ad_flags, ARRAY_SIZE(ad_flags)),
        BT_DATA(BT_DATA_UUID16_ALL, ad_uuid16, ARRAY_SIZE(ad_uuid16)),
        BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME,
                sizeof(CONFIG_BT_DEVICE_NAME) - 1),
    };
    const struct bt_le_adv_param *param = BT_LE_ADV_PARAM(
        BT_LE_ADV_OPT_CONN | BT_LE_ADV_OPT_USE_IDENTITY,
        BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2, NULL);

    int err = bt_le_adv_start(param, ad, ARRAY_SIZE(ad), NULL, 0);
    if (err && err != -EALREADY)
    {
        LOG_ERR("Advertising failed to start: %d", err);
        return err;
    }
    return 0;
}

static void adv_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);
    start_advertising();
}

K_WORK_DEFINE(adv_work, adv_work_handler);

static void disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
    ARG_UNUSED(conn);
    rsc_notify_enabled = false;
#if defined(CONFIG_FOOTPOD_EARTH_BLE)
    earth_notify_enabled = false;
#endif
#if defined(CONFIG_FOOTPOD_RAW_IMU_BLE)
    raw_imu_notify_enabled = false;
#endif
    LOG_INF("BLE disconnected (reason 0x%02x), restarting advertising", reason);
    k_work_submit(&adv_work);
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .disconnected = disconnected_cb,
};

int ble_init(void)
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

    rsc_meas_attr = bt_gatt_find_by_uuid(footpod_svc.attrs,
                                         footpod_svc.attr_count,
                                         &bt_uuid_rsc_measurement.uuid);
#if defined(CONFIG_FOOTPOD_EARTH_BLE)
    earth_attr = bt_gatt_find_by_uuid(imu_svc.attrs,
                                      imu_svc.attr_count,
                                      &imu_char_uuid.uuid);
#endif
#if defined(CONFIG_FOOTPOD_RAW_IMU_BLE)
    raw_imu_attr = bt_gatt_find_by_uuid(raw_imu_svc.attrs,
                                        raw_imu_svc.attr_count,
                                        &raw_imu_char_uuid.uuid);
#endif

    LOG_INF("Bluetooth initialized");
    return start_advertising();
}

static void notify_if_enabled(const struct bt_gatt_attr *attr,
                              const void *data,
                              uint16_t len,
                              bool enabled)
{
    if (!enabled || !attr)
    {
        return;
    }
    int err = bt_gatt_notify(NULL, attr, data, len);
    if (err && err != -ENOTCONN)
    {
        LOG_WRN("BLE notify failed: %d", err);
    }
}

void ble_update_rsc(const footpod_output_t *out, int64_t now_ms)
{
    footpod_data[0] = 0x03;
    sys_put_le16(clamp_u16(out->last_speed_ms * 256.0f), &footpod_data[1]);
    footpod_data[3] = out->cadence_spm;
    sys_put_le16(clamp_u16(out->last_step_len_m * 100.0f), &footpod_data[4]);
    sys_put_le32(clamp_u32(out->total_dist_m * 10.0f), &footpod_data[6]);

    if (now_ms - last_rsc_notify_ms >= RSC_NOTIFY_INTERVAL_MS)
    {
        notify_if_enabled(rsc_meas_attr, footpod_data, sizeof(footpod_data),
                          rsc_notify_enabled);
        last_rsc_notify_ms = now_ms;
    }
}

void ble_update_earth(const footpod_output_t *out, int64_t now_ms)
{
#if defined(CONFIG_FOOTPOD_EARTH_BLE)
    if (now_ms - last_earth_notify_ms < EARTH_NOTIFY_INTERVAL_MS)
    {
        return;
    }

    uint16_t zupt_flag = out->is_stationary ? 1u : 0u;

    earth_data[0] = clamp_i16(out->eax_g * 1000.0f);
    earth_data[1] = clamp_i16(out->eay_g * 1000.0f);
    earth_data[2] = clamp_i16(out->eaz_g * 1000.0f);
    earth_data[3] = clamp_i16(out->vx * 1000.0f);
    earth_data[4] = clamp_i16(out->vy * 1000.0f);
    earth_data[5] = (int16_t)(0x10u | zupt_flag);
    notify_if_enabled(earth_attr, earth_data, sizeof(earth_data),
                      earth_notify_enabled);

    gyro_data[0] = clamp_i16(out->gyro_dps[0] * 10.0f);
    gyro_data[1] = clamp_i16(out->gyro_dps[1] * 10.0f);
    gyro_data[2] = clamp_i16(out->gyro_dps[2] * 10.0f);
    gyro_data[3] = clamp_i16(out->eaz_g * 1000.0f);
    gyro_data[4] = clamp_i16(out->vy * 1000.0f);
    gyro_data[5] = (int16_t)(0x20u | zupt_flag);
    notify_if_enabled(earth_attr, gyro_data, sizeof(gyro_data),
                      earth_notify_enabled);

    last_earth_notify_ms = now_ms;
#else
    ARG_UNUSED(out);
    ARG_UNUSED(now_ms);
#endif
}

void ble_update_raw_imu(float ax_ms2, float ay_ms2, float az_ms2,
                        const footpod_output_t *out, int64_t now_ms)
{
#if defined(CONFIG_FOOTPOD_RAW_IMU_BLE)
    raw_imu_buf.timestamp_ms = (uint32_t)now_ms;
    raw_imu_buf.ax = clamp_i16(ax_ms2 * 100.0f);
    raw_imu_buf.ay = clamp_i16(ay_ms2 * 100.0f);
    raw_imu_buf.az = clamp_i16(az_ms2 * 100.0f);
    /* out->gyro_dps is bias-corrected by FusionBias; keep rad/s * 100 output format. */
    raw_imu_buf.gx = clamp_i16(out->gyro_dps[0] * DEG_TO_RAD * 100.0f);
    raw_imu_buf.gy = clamp_i16(out->gyro_dps[1] * DEG_TO_RAD * 100.0f);
    raw_imu_buf.gz = clamp_i16(out->gyro_dps[2] * DEG_TO_RAD * 100.0f);
    raw_imu_buf.step_flag = out->step_committed ? 1 : 0;

    notify_if_enabled(raw_imu_attr, &raw_imu_buf, sizeof(raw_imu_buf),
                      raw_imu_notify_enabled);
#else
    ARG_UNUSED(ax_ms2);
    ARG_UNUSED(ay_ms2);
    ARG_UNUSED(az_ms2);
    ARG_UNUSED(out);
    ARG_UNUSED(now_ms);
#endif
}

#endif /* CONFIG_BT */
