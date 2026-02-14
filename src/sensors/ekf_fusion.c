#include "sensors/ekf_fusion.h"

#include <math.h>
#include <string.h>

#include "EKF.h"
#include "matrixMath.h"

#define EKF_N 6u
#define EKF_M 5u

#define EARTH_RADIUS_M 6378137.0f
#define DEG_TO_RAD (0.017453292519943295769f)

#define GNSS_POS_STD_M 4.0
#define GNSS_ALT_STD_M 6.0
#define GNSS_VEL_STD_MPS 1.5
#define BARO_ALT_STD_M 3.0
#define LARGE_NOISE 1000000.0

typedef struct ekf_ctx_s
{
    bool initialized;
    bool originSet;
    float refLatDeg;
    float refLonDeg;
    uint8_t sats;
    float hdop;
    uint32_t lastTickMs;
    EKFState ekf;
    EKFMeasurement meas;
} ekf_ctx_t;

static ekf_ctx_t g_ctx = {0};

static bool ekf_state_is_finite(void)
{
    uint32_t i;

    for (i = 0u; i < EKF_N; ++i)
    {
        if (!isfinite((double) ACCESS_MATRIX(*(g_ctx.ekf.x), i, 0)))
        {
            return false;
        }
    }

    return true;
}

static bool gnss_sample_is_valid(const sam_m8q_sample_t* gnss)
{
    if (gnss == NULL)
    {
        return false;
    }

    return isfinite((double) gnss->latitude_deg) &&
           isfinite((double) gnss->longitude_deg) &&
           isfinite((double) gnss->altitude_m) &&
           isfinite((double) gnss->speed_mps) &&
           isfinite((double) gnss->course_deg);
}

static void set_identity(EKFMatrix* A)
{
    uint32_t r;
    uint32_t c;

    for (r = 0u; r < EKF_N; ++r)
    {
        for (c = 0u; c < EKF_N; ++c)
        {
            SET_MATRIX(*A, r, c, (r == c) ? 1.0 : 0.0);
        }
    }
}

static void transition_update_A(EKFMatrix* A, EKFMatrix* x, EKFState* ekf, double time, void* userData)
{
    const float* dt = (const float*) userData;
    float dt_s = 0.0f;

    (void) x;
    (void) ekf;
    (void) time;

    if (dt != NULL)
    {
        dt_s = *dt;
    }

    if (dt_s < 0.0f)
    {
        dt_s = 0.0f;
    }
    if (dt_s > 1.0f)
    {
        dt_s = 1.0f;
    }

    set_identity(A);
    SET_MATRIX(*A, 0, 3, dt_s);
    SET_MATRIX(*A, 1, 4, dt_s);
    SET_MATRIX(*A, 2, 5, dt_s);
}

static void transition_f(EKFMatrix* x, EKFMatrix* x_predicted, EKFState* ekf, void* userData)
{
    const float* dt = (const float*) userData;
    float dt_s = 0.0f;

    (void) ekf;

    if (dt != NULL)
    {
        dt_s = *dt;
    }

    if (dt_s < 0.0f)
    {
        dt_s = 0.0f;
    }
    if (dt_s > 1.0f)
    {
        dt_s = 1.0f;
    }

    SET_MATRIX(*x_predicted, 0, 0, ACCESS_MATRIX(*x, 0, 0) + ACCESS_MATRIX(*x, 3, 0) * dt_s);
    SET_MATRIX(*x_predicted, 1, 0, ACCESS_MATRIX(*x, 1, 0) + ACCESS_MATRIX(*x, 4, 0) * dt_s);
    SET_MATRIX(*x_predicted, 2, 0, ACCESS_MATRIX(*x, 2, 0) + ACCESS_MATRIX(*x, 5, 0) * dt_s);
    SET_MATRIX(*x_predicted, 3, 0, ACCESS_MATRIX(*x, 3, 0));
    SET_MATRIX(*x_predicted, 4, 0, ACCESS_MATRIX(*x, 4, 0));
    SET_MATRIX(*x_predicted, 5, 0, ACCESS_MATRIX(*x, 5, 0));
}

static void measurement_h(EKFMatrix* x, EKFMatrix* z, EKFState* ekf, void* userData)
{
    (void) ekf;
    (void) userData;

    SET_MATRIX(*z, 0, 0, ACCESS_MATRIX(*x, 0, 0));
    SET_MATRIX(*z, 1, 0, ACCESS_MATRIX(*x, 1, 0));
    SET_MATRIX(*z, 2, 0, ACCESS_MATRIX(*x, 2, 0));
    SET_MATRIX(*z, 3, 0, ACCESS_MATRIX(*x, 3, 0));
    SET_MATRIX(*z, 4, 0, ACCESS_MATRIX(*x, 4, 0));
}

static void jacobian_f(EKFMatrix* x, EKFMatrix* J, EKFState* ekf, void* userData)
{
    /* For this linear CV model, F is exactly the state transition A matrix. */
    transition_update_A(J, x, ekf, 0.0, userData);
}

static void jacobian_h(EKFMatrix* x, EKFMatrix* J, EKFState* ekf, void* userData)
{
    uint32_t r;
    uint32_t c;

    (void) x;
    (void) ekf;
    (void) userData;

    for (r = 0u; r < EKF_M; ++r)
    {
        for (c = 0u; c < EKF_N; ++c)
        {
            SET_MATRIX(*J, r, c, 0.0);
        }
    }

    /* Measurement model maps [x y z vx vy] directly from state [x y z vx vy vz]. */
    SET_MATRIX(*J, 0, 0, 1.0);
    SET_MATRIX(*J, 1, 1, 1.0);
    SET_MATRIX(*J, 2, 2, 1.0);
    SET_MATRIX(*J, 3, 3, 1.0);
    SET_MATRIX(*J, 4, 4, 1.0);
}

static float pressure_to_altitude_m(float pressure_pa)
{
    const float p0 = 101325.0f;
    float ratio = pressure_pa / p0;

    if (ratio <= 0.0f)
    {
        return 0.0f;
    }

    return 44330.0f * (1.0f - powf(ratio, 0.19029495f));
}

static void set_R_for_gnss(void)
{
    SET_MATRIX(*(g_ctx.ekf.R), 0, 0, GNSS_POS_STD_M * GNSS_POS_STD_M);
    SET_MATRIX(*(g_ctx.ekf.R), 1, 1, GNSS_POS_STD_M * GNSS_POS_STD_M);
    SET_MATRIX(*(g_ctx.ekf.R), 2, 2, GNSS_ALT_STD_M * GNSS_ALT_STD_M);
    SET_MATRIX(*(g_ctx.ekf.R), 3, 3, GNSS_VEL_STD_MPS * GNSS_VEL_STD_MPS);
    SET_MATRIX(*(g_ctx.ekf.R), 4, 4, GNSS_VEL_STD_MPS * GNSS_VEL_STD_MPS);
}

static void set_R_for_baro(void)
{
    SET_MATRIX(*(g_ctx.ekf.R), 0, 0, LARGE_NOISE);
    SET_MATRIX(*(g_ctx.ekf.R), 1, 1, LARGE_NOISE);
    SET_MATRIX(*(g_ctx.ekf.R), 2, 2, BARO_ALT_STD_M * BARO_ALT_STD_M);
    SET_MATRIX(*(g_ctx.ekf.R), 3, 3, LARGE_NOISE);
    SET_MATRIX(*(g_ctx.ekf.R), 4, 4, LARGE_NOISE);
}

static void set_state_from_gnss(const sam_m8q_sample_t* gnss)
{
    float courseRad = gnss->course_deg * DEG_TO_RAD;
    float vx = gnss->speed_mps * sinf(courseRad);
    float vy = gnss->speed_mps * cosf(courseRad);

    SET_MATRIX(*(g_ctx.ekf.x), 0, 0, 0.0);
    SET_MATRIX(*(g_ctx.ekf.x), 1, 0, 0.0);
    SET_MATRIX(*(g_ctx.ekf.x), 2, 0, gnss->altitude_m);
    SET_MATRIX(*(g_ctx.ekf.x), 3, 0, vx);
    SET_MATRIX(*(g_ctx.ekf.x), 4, 0, vy);
    SET_MATRIX(*(g_ctx.ekf.x), 5, 0, 0.0);
}

static void set_measurement_from_gnss(const sam_m8q_sample_t* gnss)
{
    float latRad = g_ctx.refLatDeg * DEG_TO_RAD;
    float dLatRad = (gnss->latitude_deg - g_ctx.refLatDeg) * DEG_TO_RAD;
    float dLonRad = (gnss->longitude_deg - g_ctx.refLonDeg) * DEG_TO_RAD;
    float courseRad = gnss->course_deg * DEG_TO_RAD;

    SET_MATRIX(*(g_ctx.meas.z), 0, 0, EARTH_RADIUS_M * cosf(latRad) * dLonRad);
    SET_MATRIX(*(g_ctx.meas.z), 1, 0, EARTH_RADIUS_M * dLatRad);
    SET_MATRIX(*(g_ctx.meas.z), 2, 0, gnss->altitude_m);
    SET_MATRIX(*(g_ctx.meas.z), 3, 0, gnss->speed_mps * sinf(courseRad));
    SET_MATRIX(*(g_ctx.meas.z), 4, 0, gnss->speed_mps * cosf(courseRad));
}

static void set_measurement_from_baro(const bmp384_sample_t* bmp)
{
    SET_MATRIX(*(g_ctx.meas.z), 0, 0, ACCESS_MATRIX(*(g_ctx.ekf.x), 0, 0));
    SET_MATRIX(*(g_ctx.meas.z), 1, 0, ACCESS_MATRIX(*(g_ctx.ekf.x), 1, 0));
    SET_MATRIX(*(g_ctx.meas.z), 2, 0, pressure_to_altitude_m(bmp->pressure_pa));
    SET_MATRIX(*(g_ctx.meas.z), 3, 0, ACCESS_MATRIX(*(g_ctx.ekf.x), 3, 0));
    SET_MATRIX(*(g_ctx.meas.z), 4, 0, ACCESS_MATRIX(*(g_ctx.ekf.x), 4, 0));
}

void ekf_fusion_init(void)
{
    EKFConfigOptions options = {0};

    memset(&g_ctx, 0, sizeof(g_ctx));

    STATIC_ALLOC_EKF_DIRECTIVE((&g_ctx.ekf), EKF_N, EKF_M);
    STATIC_MATRIX_DIRECTIVE(g_ctx.meas.z, EKF_M, 1, meas_z);

    {
        EKFMatrix* x0 = NULL;
        EKFMatrix* P0 = NULL;
        EKFMatrix* Q = NULL;
        EKFMatrix* R = NULL;
        EKFMatrix* A = NULL;
        uint32_t i;

        STATIC_MATRIX_DIRECTIVE(x0, EKF_N, 1, x0_);
        STATIC_MATRIX_DIRECTIVE(P0, EKF_N, EKF_N, p0_);
        STATIC_MATRIX_DIRECTIVE(Q, EKF_N, EKF_N, q_);
        STATIC_MATRIX_DIRECTIVE(R, EKF_M, EKF_M, r_);
        STATIC_MATRIX_DIRECTIVE(A, EKF_N, EKF_N, a_);

        set_identity(A);
        for (i = 0u; i < EKF_N; ++i)
        {
            SET_MATRIX(*x0, i, 0, 0.0);
        }

        for (i = 0u; i < EKF_N; ++i)
        {
            uint32_t j;
            for (j = 0u; j < EKF_N; ++j)
            {
                SET_MATRIX(*P0, i, j, 0.0);
                SET_MATRIX(*Q, i, j, 0.0);
            }
        }

        SET_MATRIX(*P0, 0, 0, 25.0);
        SET_MATRIX(*P0, 1, 1, 25.0);
        SET_MATRIX(*P0, 2, 2, 36.0);
        SET_MATRIX(*P0, 3, 3, 9.0);
        SET_MATRIX(*P0, 4, 4, 9.0);
        SET_MATRIX(*P0, 5, 5, 9.0);

        SET_MATRIX(*Q, 0, 0, 0.05);
        SET_MATRIX(*Q, 1, 1, 0.05);
        SET_MATRIX(*Q, 2, 2, 0.05);
        SET_MATRIX(*Q, 3, 3, 0.25);
        SET_MATRIX(*Q, 4, 4, 0.25);
        SET_MATRIX(*Q, 5, 5, 0.25);

        {
            uint32_t r_i;
            uint32_t r_j;
            for (r_i = 0u; r_i < EKF_M; ++r_i)
            {
                for (r_j = 0u; r_j < EKF_M; ++r_j)
                {
                    SET_MATRIX(*R, r_i, r_j, 0.0);
                }
            }
        }

        SET_MATRIX(*R, 0, 0, GNSS_POS_STD_M * GNSS_POS_STD_M);
        SET_MATRIX(*R, 1, 1, GNSS_POS_STD_M * GNSS_POS_STD_M);
        SET_MATRIX(*R, 2, 2, GNSS_ALT_STD_M * GNSS_ALT_STD_M);
        SET_MATRIX(*R, 3, 3, GNSS_VEL_STD_MPS * GNSS_VEL_STD_MPS);
        SET_MATRIX(*R, 4, 4, GNSS_VEL_STD_MPS * GNSS_VEL_STD_MPS);

        options.x0 = x0;
        options.P0 = P0;
        options.Q = Q;
        options.R = R;
        options.A = A;
    }

    options.n = EKF_N;
    options.numberOfMeasurements = EKF_M;
    options.updateAMatrix = transition_update_A;
    options.f = transition_f;
    options.h = measurement_h;
    options.jacobianF = jacobian_f;
    options.jacobianH = jacobian_h;
    options.useFiniteDifferenceJacobian = false;
    options.mallocFlag = false;

    if (EKFInit(&g_ctx.ekf, &options) == EKF_SUCCESS)
    {
        g_ctx.initialized = true;
    }
}

bool ekf_fusion_ingest(const sensor_sample_t* sample, ekf_fused_state_t* state_out)
{
    float dtS = 0.0f;
    EKFReturnCodes ret;

    if ((sample == NULL) || (state_out == NULL) || !g_ctx.initialized)
    {
        return false;
    }

    if (g_ctx.lastTickMs != 0u)
    {
        uint32_t dtMs = sample->tick_ms - g_ctx.lastTickMs;
        dtS = ((float) dtMs) * 0.001f;
        if (dtS > 1.0f)
        {
            dtS = 1.0f;
        }
    }
    g_ctx.lastTickMs = sample->tick_ms;

    ret = EKFPredict(&g_ctx.ekf, 0.0, &dtS);
    if ((ret != EKF_SUCCESS) || !ekf_state_is_finite())
    {
        ekf_fusion_init();
        return false;
    }

    if ((sample->id == SENSOR_ID_SAM_M8Q) && sample->data.sam_m8q.valid_fix && gnss_sample_is_valid(&sample->data.sam_m8q))
    {
        if (!g_ctx.originSet)
        {
            g_ctx.refLatDeg = sample->data.sam_m8q.latitude_deg;
            g_ctx.refLonDeg = sample->data.sam_m8q.longitude_deg;
            g_ctx.originSet = true;
            set_state_from_gnss(&sample->data.sam_m8q);
        }

        if (g_ctx.originSet)
        {
            g_ctx.sats = sample->data.sam_m8q.satellites;
            g_ctx.hdop = sample->data.sam_m8q.hdop;
            set_measurement_from_gnss(&sample->data.sam_m8q);
            set_R_for_gnss();
            ret = EKFUpdate(&g_ctx.ekf, &g_ctx.meas);
            if ((ret != EKF_SUCCESS) || !ekf_state_is_finite())
            {
                ekf_fusion_init();
                return false;
            }
        }
    }
    else if ((sample->id == SENSOR_ID_BMP384) && g_ctx.originSet)
    {
        if ((!isfinite((double) sample->data.bmp384.pressure_pa)) ||
            (sample->data.bmp384.pressure_pa < 30000.0f) ||
            (sample->data.bmp384.pressure_pa > 120000.0f))
        {
            return false;
        }

        set_measurement_from_baro(&sample->data.bmp384);
        set_R_for_baro();
        ret = EKFUpdate(&g_ctx.ekf, &g_ctx.meas);
        if ((ret != EKF_SUCCESS) || !ekf_state_is_finite())
        {
            ekf_fusion_init();
            return false;
        }
    }

    memset(state_out, 0, sizeof(*state_out));
    if (!g_ctx.originSet)
    {
        return false;
    }

    state_out->valid = true;
    state_out->x_m = (float) ACCESS_MATRIX(*(g_ctx.ekf.x), 0, 0);
    state_out->y_m = (float) ACCESS_MATRIX(*(g_ctx.ekf.x), 1, 0);
    state_out->z_m = (float) ACCESS_MATRIX(*(g_ctx.ekf.x), 2, 0);
    state_out->vx_mps = (float) ACCESS_MATRIX(*(g_ctx.ekf.x), 3, 0);
    state_out->vy_mps = (float) ACCESS_MATRIX(*(g_ctx.ekf.x), 4, 0);
    state_out->vz_mps = (float) ACCESS_MATRIX(*(g_ctx.ekf.x), 5, 0);
    state_out->ref_lat_deg = g_ctx.refLatDeg;
    state_out->ref_lon_deg = g_ctx.refLonDeg;
    state_out->sats = g_ctx.sats;
    state_out->hdop = g_ctx.hdop;
    state_out->tick_ms = sample->tick_ms;

    return true;
}
