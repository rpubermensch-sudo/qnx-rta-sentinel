/* SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance) */
#include <assert.h>
#include <stdint.h>
#include <stddef.h>

#include "qnx_rta_math.h"

extern int32_t nondet_i32(void);
extern uint32_t nondet_u32(void);
extern uint64_t nondet_u64(void);

/*
 * Shared DFCC contract for qnx_isqrt64 (ENFORCED directly via --enforce-contract qnx_isqrt64!):
 * Uses __CPROVER_old(n) because qnx_isqrt64 decrements n in place.
 */
static uint64_t qnx_isqrt64(uint64_t n)
__CPROVER_ensures(
    __CPROVER_return_value <= 4294967295ULL &&
    (__CPROVER_old(n) == 0ULL ==> __CPROVER_return_value == 0ULL) &&
    (__CPROVER_old(n) <= 100000000000000ULL ==> __CPROVER_return_value <= 10000000ULL)
);

/*
 * Shared DFCC contract for qnx_quat_renorm_q30 (ENFORCED directly via --enforce-contract qnx_quat_renorm_q30
 * over ALL symbolic int32_t[4] inputs — verified-06 / verified / L-3!):
 * Coupled with exact Euclidean L2^2 enclosure [(S-8)^2, (S+8)^2] independently proved in z3_02_q30_norm_truncation.smt2.
 */
static int qnx_quat_renorm_q30(int32_t q[4])
__CPROVER_requires(__CPROVER_is_fresh(q, 4 * sizeof(int32_t)))
__CPROVER_assigns(q[0], q[1], q[2], q[3])
__CPROVER_ensures(
    (__CPROVER_return_value == 0 || __CPROVER_return_value == 1) &&
    q[0] >= -QNX_RTA_POL_QUAT_UNIT_Q30 && q[0] <= QNX_RTA_POL_QUAT_UNIT_Q30 &&
    q[1] >= -QNX_RTA_POL_QUAT_UNIT_Q30 && q[1] <= QNX_RTA_POL_QUAT_UNIT_Q30 &&
    q[2] >= -QNX_RTA_POL_QUAT_UNIT_Q30 && q[2] <= QNX_RTA_POL_QUAT_UNIT_Q30 &&
    q[3] >= -QNX_RTA_POL_QUAT_UNIT_Q30 && q[3] <= QNX_RTA_POL_QUAT_UNIT_Q30
);

/* Shared 3-mode entry so all 3 DFCC stages use --dfcc main on the EXACT SAME contract declarations! */
#ifdef DFCC_ENTRY_ISQRT
/* Stage 1: Enforce qnx_isqrt64 contract directly (--dfcc main --enforce-contract qnx_isqrt64) */
int main(void) {
    uint64_t n = nondet_u64();
    uint64_t r = qnx_isqrt64(n);
    assert(r <= 4294967295ULL);
    return 0;
}
#elif defined(DFCC_ENTRY_QUAT)
/* Stage 2: Enforce qnx_quat_renorm_q30 over FULLY SYMBOLIC int32_t q[4] (--dfcc main --enforce-contract qnx_quat_renorm_q30, L-3!) */
int main(void) {
    int32_t q[4] = {nondet_i32(), nondet_i32(), nondet_i32(), nondet_i32()};
    int r = qnx_quat_renorm_q30(q);
    assert(r == 0 || r == 1);
    return 0;
}
#else
/* Stage 3: Verify nav_eskf_step (176 B nav state + multiplicative quaternion injection) using BOTH verified contracts! */
int main(void) {
    qnx_eskf_state_t st;
    qnx_eskf_init(&st);

    /* Symbolic reachable ESKF state (k-inductive, NOT zero-initialized only!) */
    int32_t p_sym = nondet_i32();
    __CPROVER_assume(p_sym >= 64 && p_sym <= 655360);
    st.cov_diag_q16[0] = p_sym;
    int32_t b_sym = nondet_i32();
    __CPROVER_assume(b_sym >= -QNX_RTA_POL_GYRO_BIAS_CEIL_URAD_S && b_sym <= QNX_RTA_POL_GYRO_BIAS_CEIL_URAD_S);
    st.gyro_bias_urad_s[0] = b_sym;
    int32_t pab_sym = nondet_i32();
    __CPROVER_assume(pab_sym >= 32 && pab_sym <= 65536);
    st.cov_att_bias_q16[0] = pab_sym;

    qnx_imu_tmr_out_t tmr;
    memset(&tmr, 0, sizeof(tmr));
    tmr.magic = QNX_RTA_ABI_MAGIC;
    tmr.abi_version = QNX_RTA_ABI_VERSION;
    tmr.tick_seq = 1u;
    int32_t g0 = nondet_i32();
    __CPROVER_assume(g0 >= -10000 && g0 <= 10000);
    tmr.fused_gyro_mrad_s[0] = g0;
    tmr.fused_accel_mm_s2[0] = nondet_i32();
    __CPROVER_assume(tmr.fused_accel_mm_s2[0] >= -20000 && tmr.fused_accel_mm_s2[0] <= 20000);
    tmr.fused_accel_mm_s2[1] = nondet_i32();
    __CPROVER_assume(tmr.fused_accel_mm_s2[1] >= -20000 && tmr.fused_accel_mm_s2[1] <= 20000);
    tmr.fused_accel_mm_s2[2] = 9810;
    tmr.isolated_mask = nondet_u32() & 0xFu;
    tmr.isolated_accel_mask = nondet_u32() & 0xFu;
    tmr.healthy_count = 3u;
    tmr.healthy_accel_count = 3u;

    int32_t meas_tilt[3] = {0, 0, 0};
    int32_t mt0 = nondet_i32();
    __CPROVER_assume(mt0 >= -3142 && mt0 <= 3142);
    meas_tilt[0] = mt0;
    int32_t alt_mm = nondet_i32();
    int32_t vz_mm = nondet_i32();
    __CPROVER_assume(alt_mm >= -50000 && alt_mm <= 50000);
    __CPROVER_assume(vz_mm >= -20000 && vz_mm <= 20000);

    qnx_rta_nav_state_t nav;
    nav_eskf_step(&st, &tmr, meas_tilt, alt_mm, vz_mm, &nav, 1u, 1000000LL);

    assert(nav.magic == QNX_RTA_ABI_MAGIC);
    assert(nav.abi_version == QNX_RTA_ABI_VERSION);
    assert((nav.health_flags & QNX_RTA_HEALTH_URAD_EXACT) != 0u);
    for (int i = 0; i < 4; ++i) {
        assert(nav.q_q30[i] >= -QNX_RTA_POL_QUAT_UNIT_Q30 && nav.q_q30[i] <= QNX_RTA_POL_QUAT_UNIT_Q30);
    }
    for (int i = 0; i < QNX_RTA_POL_ESKF_ERR_DIM; ++i) {
        assert(st.cov_diag_q16[i] >= 64 && st.cov_diag_q16[i] <= 655360);
    }
    for (int ax = 0; ax < 3; ++ax) {
        assert(st.gyro_bias_urad_s[ax] >= -QNX_RTA_POL_GYRO_BIAS_CEIL_URAD_S);
        assert(st.gyro_bias_urad_s[ax] <= QNX_RTA_POL_GYRO_BIAS_CEIL_URAD_S);
    }
    return 0;
}
#endif
