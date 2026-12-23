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

LOG_MODULE_REGISTER(FOOTPOD, LOG_LEVEL_DBG);

/* UART output format:
 * 1 = format for https://adafruit.github.io/Adafruit_WebSerial_3DModelViewer ("Orientation: yaw, pitch, roll")
 * 0 = CSV ("ax ay az gx gy gz steps")
 */
#define OUTPUT_MODE_3D 0

#define RAD_TO_DEG 57.2957795f
#define G_TO_MS2 9.80665f
#define SAMPLE_RATE_HZ 100.0f

/* Zero Velocity Update params */
#define ZUPT_GYRO_THRESH_DPS 25.0f // [deg/s]
#define ZUPT_ACCEL_THRESH_G 0.20f  // [g]
#define ZUPT_CONFIRM_SAMPLES 5
#define MIN_STEP_TIME_MS 250

#if defined(CONFIG_BT)

/* Bluetooth SIG RSC Measurement (0x2A53):
 * Byte 0:     Flags = 0x03 (bit 0: Stride Length present, bit 1: Total Distance present)
 * Bytes 1-2:  Instantaneous Speed (uint16 LE, 1/256 m/s)
 * Byte 3:     Instantaneous Cadence (uint8, 1/min = SPM)
 * Bytes 4-5:  Instantaneous Stride Length (uint16 LE, unit = cm)
 * Bytes 6-9:  Total Distance (uint32 LE, unit = decimeter)
 */

static uint8_t footpod_data[10];

/* RSC Feature (0x2A54) - uint16 LE: bit 0 = Stride Length, bit 1 = Total Distance */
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
static const struct bt_uuid_128 earth_char_uuid = BT_UUID_INIT_128(
    BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x1234, 0x1234, 0x123456789014));

static int16_t imu_data[6];

/* [0..2]: eax, eay, eaz [mg]; [3]: vx [mm/s]; [4]: vy [mm/s]; [5]: is_stationary (0/1) */
static int16_t earth_data[6];

static ssize_t imu_read(
    struct bt_conn *conn,
    const struct bt_gatt_attr *attr,
    void* buf,
    uint16_t len,
    uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset, imu_data, sizeof(imu_data));
}

static ssize_t earth_read(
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

static void earth_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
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
        imu_data),
    BT_GATT_CCC(imu_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
    BT_GATT_CHARACTERISTIC(&earth_char_uuid.uuid,
        BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_READ,
        earth_read,
        NULL,
        earth_data),
    BT_GATT_CCC(earth_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),);

static int start_advertising(void)
{
    static const uint8_t ad_flags[] = {BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR};
    static const uint8_t ad_uuid16[] = {0x14, 0x18}; // RSC Service 0x1814 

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

    FusionBias bias;
    FusionBiasInitialise(&bias);
    const FusionBiasSettings bias_settings = {
        .sampleRate = SAMPLE_RATE_HZ,
        .stationaryThreshold = 3.0f,
        .stationaryPeriod = 0.5f,
    };
    FusionBiasSetSettings(&bias, &bias_settings);

    FusionAhrs ahrs;
    FusionAhrsInitialise(&ahrs);
    const FusionAhrsSettings ahrs_settings = {
        .sampleRate = SAMPLE_RATE_HZ,
        .convention = FusionConventionNwu,
        .gain = 0.5f,
        .gyroscopeRange = 2000.0f,
        .accelerationRejection = 10.0f,
        .magneticRejection = 0.0f,
        .rejectionTimeout = 2.0f,
    };
    FusionAhrsSetSettings(&ahrs, &ahrs_settings);

    struct sensor_value accel[3];
    struct sensor_value gyro[3];

    uint32_t steps = 0;
    int zupt_count = 0;
    bool is_stationary = true;
    int64_t last_step_ms = k_uptime_get();

    float vx = 0.0f, vy = 0.0f, vz = 0.0f;
    float px = 0.0f, py = 0.0f;
    float last_step_len_m = 0.0f;
    float last_speed_ms = 0.0f;
    uint8_t last_cadence_spm = 0;
    float total_dist_m = 0.0f;

#if defined(CONFIG_BT)
    int64_t last_notify_ms = 0;
    int64_t last_imu_notify_ms = 0;
#endif

    int64_t last_time_ms = k_uptime_get();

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

        /* unit == m/s^2 */
        float ax_ms2 = (float)accel[0].val1 + (float)accel[0].val2 / 1000000.0f;
        float ay_ms2 = (float)accel[1].val1 + (float)accel[1].val2 / 1000000.0f;
        float az_ms2 = (float)accel[2].val1 + (float)accel[2].val2 / 1000000.0f;

        FusionVector accelerometer = {{
            ax_ms2 / G_TO_MS2,
            ay_ms2 / G_TO_MS2,
            az_ms2 / G_TO_MS2,
        }};

        FusionVector gyroscope = {{
            ((float)gyro[0].val1 + (float)gyro[0].val2 / 1000000.0f) * RAD_TO_DEG,
            ((float)gyro[1].val1 + (float)gyro[1].val2 / 1000000.0f) * RAD_TO_DEG,
            ((float)gyro[2].val1 + (float)gyro[2].val2 / 1000000.0f) * RAD_TO_DEG,
        }};

        gyroscope = FusionBiasUpdate(&bias, gyroscope);
        FusionAhrsSetSamplePeriod(&ahrs, dt);
        FusionAhrsUpdateNoMagnetometer(&ahrs, gyroscope, accelerometer);

        FusionVector earth_accel_g = FusionAhrsGetEarthAcceleration(&ahrs);
        float eax = earth_accel_g.axis.x * G_TO_MS2;
        float eay = earth_accel_g.axis.y * G_TO_MS2;
        float eaz = earth_accel_g.axis.z * G_TO_MS2;

        float gyro_norm = sqrtf(gyroscope.axis.x * gyroscope.axis.x +
                                gyroscope.axis.y * gyroscope.axis.y +
                                gyroscope.axis.z * gyroscope.axis.z);
        float acc_norm_g = sqrtf(accelerometer.axis.x * accelerometer.axis.x +
                                 accelerometer.axis.y * accelerometer.axis.y +
                                 accelerometer.axis.z * accelerometer.axis.z);
        bool sample_stationary = (gyro_norm < ZUPT_GYRO_THRESH_DPS) &&
                                 (fabsf(acc_norm_g - 1.0f) < ZUPT_ACCEL_THRESH_G);
        if (sample_stationary)
        {
            if (zupt_count < ZUPT_CONFIRM_SAMPLES)
            {
                zupt_count++;
            }
        }
        else
        {
            zupt_count = 0;
        }
        if (zupt_count >= ZUPT_CONFIRM_SAMPLES)
        {
            if (!is_stationary)
            {
                int64_t step_duration_ms = now - last_step_ms;
                float step_len = sqrtf(px * px + py * py);
                if (step_duration_ms >= MIN_STEP_TIME_MS &&
                    step_len > 0.15f && step_len < 3.0f)
                {
                    steps++;
                    last_step_ms = now;
                    last_step_len_m = step_len;
                    total_dist_m += step_len;
                    float step_duration_s = (float)step_duration_ms / 1000.0f;
                    last_speed_ms = step_len / step_duration_s;

                    float cadence = (60.0f / step_duration_s) * 2.0f;
                    if (cadence > 255.0f)
                    {
                        cadence = 255.0f;
                    }
                    last_cadence_spm = (uint8_t)cadence;
#if !OUTPUT_MODE_3D
                    LOG_INF("Step #%u: len=%.2f m, v=%.2f m/s, cad=%u SPM, dist=%.2f m",
                            steps, (double)last_step_len_m, (double)last_speed_ms,
                            last_cadence_spm, (double)total_dist_m);
#endif
                }
                else
                {
                    last_step_ms = now;
                }
                px = 0.0f;
                py = 0.0f;
            }
            // TODO: implement de-drifting
            vx = 0.0f;
            vy = 0.0f;
            vz = 0.0f;
            is_stationary = true;
        }
        else
        {
            is_stationary = false;
            vx += eax * dt;
            vy += eay * dt;
            vz += eaz * dt;
            px += vx * dt;
            py += vy * dt;
        }

        if (is_stationary && (now - last_step_ms > 2500))
        {
            last_speed_ms = 0.0f;
            last_cadence_spm = 0;
        }
#if OUTPUT_MODE_3D
        const FusionEuler euler = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&ahrs));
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
               ax_u, ay_u, az_u, gx_u, gy_u, gz_u, steps);
#endif
#if defined(CONFIG_BT)
        // Bluetooth SIG RSC (0x2A53)
        footpod_data[0] = 0x03; 
        // Flags: Stride Length + Total Distance present */
        // Instantaneous Speed: 1/256 m/s (uint16 LE)
        uint16_t speed_rsc = (uint16_t)(last_speed_ms * 256.0f);
        sys_put_le16(speed_rsc, &footpod_data[1]);
        /* Instantaneous Cadence: SPM (uint8, 1 byte) */
        footpod_data[3] = last_cadence_spm;
        /* Instantaneous Stride Length: cm (uint16 LE) */
        uint16_t stride_cm = (uint16_t)(last_step_len_m * 100.0f);
        sys_put_le16(stride_cm, &footpod_data[4]);
        /* Total Distance: decimeters 0.1 m (uint32 LE, 4 bytes) */
        uint32_t dist_dm = (uint32_t)(total_dist_m * 10.0f);
        sys_put_le32(dist_dm, &footpod_data[6]);
        /* BLE notify RSC every 500 ms (2 Hz) */
        if (now - last_notify_ms >= 500)
        {
            bt_gatt_notify(NULL, &footpod_svc.attrs[2], footpod_data, sizeof(footpod_data));
            last_notify_ms = now;
        }
        /* BLE notify raw IMU every 100 ms (10 Hz) */
        if (now - last_imu_notify_ms >= 100)
        {
            imu_data[0] = clamp_i16(ax_ms2 * 1000.0f / G_TO_MS2);
            imu_data[1] = clamp_i16(ay_ms2 * 1000.0f / G_TO_MS2);
            imu_data[2] = clamp_i16(az_ms2 * 1000.0f / G_TO_MS2);
            imu_data[3] = clamp_i16(gyroscope.axis.x * 10.0f);
            imu_data[4] = clamp_i16(gyroscope.axis.y * 10.0f);
            imu_data[5] = clamp_i16(gyroscope.axis.z * 10.0f);
            bt_gatt_notify(NULL, &imu_svc.attrs[2], imu_data, sizeof(imu_data));

            earth_data[0] = clamp_i16(earth_accel_g.axis.x * 1000.0f);
            earth_data[1] = clamp_i16(earth_accel_g.axis.y * 1000.0f);
            earth_data[2] = clamp_i16(earth_accel_g.axis.z * 1000.0f);
            earth_data[3] = clamp_i16(vx * 1000.0f);
            earth_data[4] = clamp_i16(vy * 1000.0f);
            earth_data[5] = is_stationary ? 1 : 0;
            bt_gatt_notify(NULL, &imu_svc.attrs[5], earth_data, sizeof(earth_data));
    
            last_imu_notify_ms = now;
        }
#endif /* CONFIG_BT */
        k_msleep(10);
    }
}