#ifndef FOOTPOD_BLE_H
#define FOOTPOD_BLE_H

#include <stdint.h>
#include "footpod_algo_types.h"

#if defined(CONFIG_BT)

int ble_init(void);
void ble_update_rsc(const footpod_output_t *out, int64_t now_ms);
void ble_update_earth(const footpod_output_t *out, int64_t now_ms);
void ble_update_raw_imu(float ax_ms2, float ay_ms2, float az_ms2,
                        const footpod_output_t *out, int64_t now_ms);

#else

static inline int ble_init(void)
{
    return 0;
}

static inline void ble_update_rsc(const footpod_output_t *out, int64_t now_ms)
{
    (void)out;
    (void)now_ms;
}

static inline void ble_update_earth(const footpod_output_t *out, int64_t now_ms)
{
    (void)out;
    (void)now_ms;
}

static inline void ble_update_raw_imu(float ax_ms2, float ay_ms2, float az_ms2,
                                      const footpod_output_t *out, int64_t now_ms)
{
    (void)ax_ms2;
    (void)ay_ms2;
    (void)az_ms2;
    (void)out;
    (void)now_ms;
}

#endif /* CONFIG_BT */

#endif /* FOOTPOD_BLE_H */
