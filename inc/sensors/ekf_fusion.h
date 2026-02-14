#ifndef HW_EKF_FUSION_H
#define HW_EKF_FUSION_H

#include <stdbool.h>
#include <stdint.h>

#include "sensors/sensor_types.h"

typedef struct ekf_fused_state_s
{
    bool valid;
    float x_m;
    float y_m;
    float z_m;
    float vx_mps;
    float vy_mps;
    float vz_mps;
    float ref_lat_deg;
    float ref_lon_deg;
    uint8_t sats;
    float hdop;
    uint32_t tick_ms;
} ekf_fused_state_t;

void ekf_fusion_init(void);
bool ekf_fusion_ingest(const sensor_sample_t* sample, ekf_fused_state_t* state_out);

#endif
