#include <stdio.h>
#include <stdlib.h>

#include "footpod_algo.h"

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <uart_samples.csv> [gyro_thresh_dps]\n", argv[0]);
        return 1;
    }

    FILE *fp = fopen(argv[1], "r");
    if (!fp) {
        perror("fopen");
        return 1;
    }

    footpod_algo_config_t cfg = footpod_algo_default_config();
    if (argc >= 3) {
        cfg.gyro_thresh_dps = strtof(argv[2], NULL);
    }

    footpod_algo_t ctx;
    footpod_algo_init(&ctx, &cfg, 0);

    char line[256];
    int64_t now_ms = 0;
    footpod_output_t out = {0};

    while (fgets(line, sizeof(line), fp)) {
        if (line[0] == '#' || line[0] == '\n' || line[0] == 'd') {
            continue;
        }

        footpod_input_t in = {0};
        if (sscanf(line, "%f,%f,%f,%f,%f,%f,%f",
                   &in.dt_s, &in.ax_ms2, &in.ay_ms2, &in.az_ms2,
                   &in.gx_rad_s, &in.gy_rad_s, &in.gz_rad_s) != 7) {
            continue;
        }

        now_ms += (int64_t)(in.dt_s * 1000.0f);
        in.now_ms = now_ms;

        footpod_algo_update(&ctx, &in, &out);
    }

    fclose(fp);

    printf("steps=%u dist=%.2f last_v=%.2f cad=%u zupt=%d\n",
           out.steps, out.total_dist_m, out.last_speed_ms,
           out.cadence_spm, out.is_stationary ? 1 : 0);
    return 0;
}