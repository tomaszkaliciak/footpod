#ifndef FOOTPOD_ALGO_H
#define FOOTPOD_ALGO_H

#include "footpod_algo_types.h"

footpod_algo_config_t footpod_algo_default_config(void);
void footpod_algo_init(footpod_algo_t *ctx, const footpod_algo_config_t *cfg, int64_t now_ms);
void footpod_algo_reset(footpod_algo_t *ctx, int64_t now_ms);
void footpod_algo_update(footpod_algo_t *ctx, const footpod_input_t *in, footpod_output_t *out);

#endif /* FOOTPOD_ALGO_H */