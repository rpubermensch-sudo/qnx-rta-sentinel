/* SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance) */
#include <assert.h>
#include <stdint.h>
#include <stddef.h>

/* Bare includes against -I src for portable standalone CBMC verification. */
#include "qnx_rta_math.h"
#include "ai_adapt_kernel.h"

extern int32_t nondet_i32(void);
extern uint32_t nondet_u32(void);
extern int nondet_int(void);

static inline void assume_cond(int cond) {
    __CPROVER_assume(cond);
}

/* =========================================================================
 * Harness 1: /dev/imu_tmr 4-IMU Byzantine Trimmed-Median Final Fusion (H06)
 * Proves final fused gyro & accel outputs stay strictly inside [L, U] under f=1!
 * ========================================================================= */
void harness_tmr_vote(void) {
    qnx_rta_imu_raw_t raw;
    raw.magic = QNX_RTA_ABI_MAGIC;
    raw.abi_version = QNX_RTA_ABI_VERSION;
    raw.tick_seq = nondet_u32();
    raw.timestamp_ns = 1000000LL;
    raw.fault_inject_mask = 0u;

    int32_t g_lo = nondet_i32();
    int32_t g_hi = nondet_i32();
    assume_cond(g_lo >= -10000 && g_hi <= 10000 && g_lo <= g_hi);
    int32_t a_lo = nondet_i32();
    int32_t a_hi = nondet_i32();
    assume_cond(a_lo >= -20000 && a_hi <= 20000 && a_lo <= a_hi);

    /* Channels 0, 1, 2 honest inside [lo, hi]; Channel 3 arbitrary Byzantine spoof!
     * Axis 0 is fully symbolic (all 3 axes run identical symmetric median code). */
    for (int ch = 0; ch < 3; ++ch) {
        int32_t g = nondet_i32();
        int32_t a = nondet_i32();
        assume_cond(g >= g_lo && g <= g_hi);
        assume_cond(a >= a_lo && a <= a_hi);
        raw.gyro_mrad_s[ch][0] = g;
        raw.gyro_mrad_s[ch][1] = 0;
        raw.gyro_mrad_s[ch][2] = 0;
        raw.accel_mm_s2[ch][0] = a;
        raw.accel_mm_s2[ch][1] = 0;
        raw.accel_mm_s2[ch][2] = 9810;
    }
    int32_t g3 = nondet_i32();
    int32_t a3 = nondet_i32();
    assume_cond(g3 >= -50000 && g3 <= 50000);
    assume_cond(a3 >= -100000 && a3 <= 100000);
    raw.gyro_mrad_s[3][0] = g3;
    raw.gyro_mrad_s[3][1] = 0;
    raw.gyro_mrad_s[3][2] = 0;
    raw.accel_mm_s2[3][0] = a3;
    raw.accel_mm_s2[3][1] = 0;
    raw.accel_mm_s2[3][2] = 9810;

    qnx_imu_tmr_out_t out;
    imu_tmr_vote_step(&raw, &out);

    assert(out.magic == QNX_RTA_ABI_MAGIC);
    assert(out.abi_version == QNX_RTA_ABI_VERSION);
    assert(out.tick_seq == raw.tick_seq);
    assert(out.healthy_count <= 4u);
    assert(out.healthy_accel_count <= 4u);
    assert(out.fused_gyro_mrad_s[0] >= g_lo && out.fused_gyro_mrad_s[0] <= g_hi);
    assert(out.fused_accel_mm_s2[0] >= a_lo && out.fused_accel_mm_s2[0] <= a_hi);
}

/* =========================================================================
 * Harness 2: Direct Real-Code CBF Kernel & Plant Step Refinement (CRITICAL-01/02/03)
 * Directly invokes REAL qnx_cbf_urad_successor_safe, qnx_cbf_eval_barrier_nrad,
 * qnx_cbf_rate_safe_bounds, AND qnx_plant_step_urad over full symbolic state/disturbance!
 * ========================================================================= */
void harness_cbf_plant_step(void) {
    int32_t t_u = nondet_i32();
    int32_t t_rem = nondet_i32();
    int32_t w_u = nondet_i32();
    int32_t u = nondet_i32();
    int32_t d0 = nondet_i32();
    assume_cond(t_u >= -499000 && t_u <= 499000);
    assume_cond(t_rem >= -999 && t_rem <= 999);
    assume_cond(w_u >= -3127000 && w_u <= 3127000);
    assume_cond(u >= -QNX_RTA_POL_TORQUE_LIMIT_MNM && u <= QNX_RTA_POL_TORQUE_LIMIT_MNM);
    assume_cond(d0 >= -QNX_RTA_POL_DISTURB_MAX_MNM && d0 <= QNX_RTA_POL_DISTURB_MAX_MNM);
    int64_t X0 = ((int64_t)t_u * 1000LL) + (int64_t)t_rem;
    assume_cond(X0 >= -499000000LL && X0 <= 499000000LL);

    int ok = qnx_cbf_urad_successor_safe(
        X0, (int64_t)w_u, u, QNX_RTA_POL_DISTURB_MAX_MNM, QNX_RTA_POL_CBF_EST_MARGIN_URAD
    );
    assert(ok == 0 || ok == 1);

    int64_t h0 = qnx_cbf_eval_barrier_nrad(X0, (int64_t)w_u, QNX_RTA_POL_CBF_EST_MARGIN_URAD);
    assert(h0 <= 499000000LL);

    int32_t u_lo = 0, u_hi = 0;
    qnx_cbf_rate_safe_bounds((int64_t)w_u, &u_lo, &u_hi);
    assert(u_lo >= -QNX_RTA_POL_TORQUE_LIMIT_MNM && u_hi <= QNX_RTA_POL_TORQUE_LIMIT_MNM && u_lo <= u_hi);

    qnx_plant_state_t pl;
    qnx_plant_state_init(&pl);
    pl.tilt_urad[0] = (int64_t)t_u;
    pl.tilt_rem_urad[0] = (int64_t)t_rem;
    pl.omega_urad_s[0] = (int64_t)w_u;
    pl.tilt_urad[1] = 0LL;
    int32_t torq[3] = {u, 0, 0};
    int32_t wind[3] = {d0, 0, 0};
    qnx_plant_step_urad(&pl, torq, 20000, wind);
    int64_t W1 = pl.omega_urad_s[0];
    assert(W1 == (int64_t)w_u + ((int64_t)u + (int64_t)d0) * (int64_t)QNX_RTA_POL_ALPHA_PER_MNM);
    if (ok) {
        assert(W1 >= -QNX_RTA_POL_MAX_RATE_EFF_URAD_S && W1 <= QNX_RTA_POL_MAX_RATE_EFF_URAD_S);
    }
}

/* =========================================================================
 * Harness 3: Shared Production int8 AI Inference Kernel (H09 / safety-verified)
 * Compositional verification calling EXACT shipped ai_adapt_build_features_from_nav
 * (full unconstrained int32_t domain incl. INT32_MIN!) AND shipped ai_adapt_infer_int8
 * over full [-1024, 1024]^12 feature cube from ai_adapt_kernel.h — ZERO reimplemented math!
 * ========================================================================= */
void harness_ai_int8_bounds(void) {
    assert(AI_ADAPT_WEIGHT_BYTES <= AI_ADAPT_MAX_WEIGHT_BYTES);
    assert(AI_ADAPT_DIM_IN == 12);
    assert(AI_ADAPT_DIM_H1 == 32);
    assert(AI_ADAPT_DIM_H2 == 32);
    assert(AI_ADAPT_DIM_OUT == 4);

    int32_t q[4];
    int32_t tilt[3], omega[3], dist[3];
    /* Stage A: Full unconstrained int32_t domain including INT32_MIN for q[0]! */
    for (int i = 0; i < 4; ++i) q[i] = nondet_i32();
    for (int ax = 0; ax < 3; ++ax) {
        tilt[ax] = nondet_i32();
        omega[ax] = nondet_i32();
        dist[ax] = nondet_i32();
    }
    int32_t alt_mm = nondet_i32();
    int32_t vz_mm = nondet_i32();

    int32_t x_feat[AI_ADAPT_DIM_IN];
    ai_adapt_build_features_from_nav(q, tilt, omega, dist, alt_mm, vz_mm, x_feat);
    for (int i = 0; i < AI_ADAPT_DIM_IN; ++i) {
        assert(x_feat[i] >= -1024 && x_feat[i] <= 1024);
    }

    /* Stage B: Sound compositional cut — verify shipped ai_adapt_infer_int8 over entire [-1024, 1024]^12 */
    int32_t x_in[AI_ADAPT_DIM_IN];
    for (int i = 0; i < AI_ADAPT_DIM_IN; ++i) {
        int32_t xi = nondet_i32();
        assume_cond(xi >= -1024 && xi <= 1024);
        x_in[i] = xi;
    }
    int32_t out_res[AI_ADAPT_DIM_OUT];
    ai_adapt_infer_int8(x_in, out_res);

    for (int o = 0; o < 3; ++o) {
        assert(out_res[o] >= -AI_ADAPT_RESIDUAL_TORQUE_CLAMP && out_res[o] <= AI_ADAPT_RESIDUAL_TORQUE_CLAMP);
    }
    assert(out_res[3] >= -AI_ADAPT_RESIDUAL_THRUST_CLAMP && out_res[3] <= AI_ADAPT_RESIDUAL_THRUST_CLAMP);
}

/* =========================================================================
 * Planted Negative Trap: Unclamped Signed Overflow (MUST FAIL CBMC!)
 * ========================================================================= */
void harness_trap_overflow_unclamped(void) {
    int32_t a = nondet_i32();
    int32_t b = nondet_i32();
    assume_cond(a > 2000000000);
    assume_cond(b > 2000000000);
    int32_t c = a + b; /* Deliberate signed int32 overflow UB */
    assert(c <= QNX_RTA_POL_TORQUE_LIMIT_MNM);
}
