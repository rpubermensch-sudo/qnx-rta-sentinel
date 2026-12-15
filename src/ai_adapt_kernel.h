/* SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance) */
/* Shared production pure-C11 int8 inference kernel (ZERO floats, ZERO malloc, ZERO signed >>). */
#ifndef QNX_RTA_AI_ADAPT_KERNEL_H
#define QNX_RTA_AI_ADAPT_KERNEL_H

#include <stdint.h>
#include "ai_adapt_weights.h"

static inline int32_t ai_clamp_i32(int64_t v, int32_t lo, int32_t hi) {
    if (v < (int64_t)lo) return lo;
    if (v > (int64_t)hi) return hi;
    return (int32_t)v;
}

static inline int32_t ai_relu_i32(int64_t v) {
    if (v <= 0) return 0;
    if (v > 2147483647LL) return 2147483647;
    return (int32_t)v;
}

/* Build normalized 12-dim integer feature vector with widened int64 abs (no INT32_MIN UB, no signed >>). */
static inline void ai_adapt_build_features_from_nav(
    const int32_t q_q30[4],
    const int32_t tilt_err_mrad[3],
    const int32_t omega_mrad_s[3],
    const int32_t disturb_est_mnm[3],
    int32_t alt_err_mm,
    int32_t vz_mm_s,
    int32_t x_out[AI_ADAPT_DIM_IN]
) {
    int64_t qw64 = (int64_t)q_q30[0];
    if (qw64 < 0) qw64 = -qw64;
    int64_t qw_err64 = (1073741824LL - qw64) / 1048576LL;
    x_out[0]  = ai_clamp_i32((int64_t)tilt_err_mrad[0], -1024, 1024);
    x_out[1]  = ai_clamp_i32((int64_t)tilt_err_mrad[1], -1024, 1024);
    x_out[2]  = ai_clamp_i32((int64_t)tilt_err_mrad[2], -1024, 1024);
    x_out[3]  = ai_clamp_i32((int64_t)omega_mrad_s[0] / 4LL, -1024, 1024);
    x_out[4]  = ai_clamp_i32((int64_t)omega_mrad_s[1] / 4LL, -1024, 1024);
    x_out[5]  = ai_clamp_i32((int64_t)omega_mrad_s[2] / 4LL, -1024, 1024);
    x_out[6]  = ai_clamp_i32((int64_t)disturb_est_mnm[0] / 4LL, -1024, 1024);
    x_out[7]  = ai_clamp_i32((int64_t)disturb_est_mnm[1] / 4LL, -1024, 1024);
    x_out[8]  = ai_clamp_i32((int64_t)disturb_est_mnm[2] / 4LL, -1024, 1024);
    x_out[9]  = ai_clamp_i32((int64_t)alt_err_mm / 2LL, -1024, 1024);
    x_out[10] = ai_clamp_i32((int64_t)vz_mm_s / 4LL, -1024, 1024);
    x_out[11] = ai_clamp_i32(qw_err64, 0, 1024);
}

/* Production 3-layer [12, 32, 32, 4] int8 MLP inference (explicit integer division, zero signed >>). */
static inline void ai_adapt_infer_int8(
    const int32_t x_in[AI_ADAPT_DIM_IN],
    int32_t out_res[AI_ADAPT_DIM_OUT]
) {
    int32_t x[AI_ADAPT_DIM_IN];
    int32_t h1[AI_ADAPT_DIM_H1];
    int32_t h2[AI_ADAPT_DIM_H2];
    for (int j = 0; j < AI_ADAPT_DIM_IN; ++j) {
        x[j] = ai_clamp_i32((int64_t)x_in[j], -1024, 1024);
    }
    for (int i = 0; i < AI_ADAPT_DIM_H1; ++i) {
        int64_t acc = (int64_t)AI_B1_I32[i];
        for (int j = 0; j < AI_ADAPT_DIM_IN; ++j) {
            acc += (int64_t)AI_W1_I8[i][j] * (int64_t)x[j];
        }
        h1[i] = ai_relu_i32(acc / 64LL);
    }
    for (int i = 0; i < AI_ADAPT_DIM_H2; ++i) {
        int64_t acc = (int64_t)AI_B2_I32[i];
        for (int j = 0; j < AI_ADAPT_DIM_H1; ++j) {
            acc += (int64_t)AI_W2_I8[i][j] * (int64_t)h1[j];
        }
        h2[i] = ai_relu_i32(acc / 64LL);
    }
    for (int o = 0; o < 3; ++o) {
        int64_t acc = (int64_t)AI_B3_I32[o];
        for (int j = 0; j < AI_ADAPT_DIM_H2; ++j) {
            acc += (int64_t)AI_W3_I8[o][j] * (int64_t)h2[j];
        }
        out_res[o] = ai_clamp_i32(
            acc / 16LL, -AI_ADAPT_RESIDUAL_TORQUE_CLAMP, AI_ADAPT_RESIDUAL_TORQUE_CLAMP
        );
    }
    {
        int64_t acc = (int64_t)AI_B3_I32[3];
        for (int j = 0; j < AI_ADAPT_DIM_H2; ++j) {
            acc += (int64_t)AI_W3_I8[3][j] * (int64_t)h2[j];
        }
        out_res[3] = ai_clamp_i32(
            acc / 16LL, -AI_ADAPT_RESIDUAL_THRUST_CLAMP, AI_ADAPT_RESIDUAL_THRUST_CLAMP
        );
    }
}

#endif /* QNX_RTA_AI_ADAPT_KERNEL_H */
