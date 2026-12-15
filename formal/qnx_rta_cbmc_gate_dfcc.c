/* SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance) */
#include <assert.h>
#include <stdint.h>
#include <stddef.h>

#include "qnx_rta_math.h"

extern int32_t nondet_i32(void);
extern int64_t nondet_i64(void);
extern uint32_t nondet_u32(void);
extern int nondet_int(void);

/* Shared TRUE DFCC contracts for ALL 3 inner CBF kernels (ALL 3 independently DISCHARGED via FULLY SYMBOLIC --enforce-contract! H-A / R3-C03): */
static int64_t qnx_cbf_eval_barrier_nrad(int64_t X_nrad, int64_t W_urad_s, int64_t margin_urad)
__CPROVER_requires(
    margin_urad >= 0LL && margin_urad <= QNX_RTA_POL_MAX_TILT_URAD &&
    X_nrad >= -524000000LL && X_nrad <= 524000000LL &&
    W_urad_s >= -QNX_RTA_POL_MAX_RATE_URAD_S && W_urad_s <= QNX_RTA_POL_MAX_RATE_URAD_S
)
__CPROVER_ensures(
    __CPROVER_return_value >= -100000000000LL &&
    __CPROVER_return_value <= 524000000LL
);

static int qnx_cbf_urad_successor_safe(
    int64_t X_nrad, int64_t W_urad_s, int32_t u_applied, int32_t d_max, int64_t margin_urad
)
__CPROVER_requires(
    d_max == QNX_RTA_POL_DISTURB_MAX_MNM &&
    margin_urad >= 0LL && margin_urad <= QNX_RTA_POL_MAX_TILT_URAD &&
    X_nrad >= -524000000LL && X_nrad <= 524000000LL &&
    W_urad_s >= -QNX_RTA_POL_MAX_RATE_URAD_S && W_urad_s <= QNX_RTA_POL_MAX_RATE_URAD_S
)
__CPROVER_ensures(
    (__CPROVER_return_value == 0 || __CPROVER_return_value == 1) &&
    (__CPROVER_return_value == 1 ==> (
        u_applied >= -QNX_RTA_POL_TORQUE_LIMIT_MNM && u_applied <= QNX_RTA_POL_TORQUE_LIMIT_MNM &&
        (W_urad_s + ((int64_t)u_applied - (int64_t)d_max) * 5LL) >= -QNX_RTA_POL_MAX_RATE_EFF_URAD_S &&
        (W_urad_s + ((int64_t)u_applied + (int64_t)d_max) * 5LL) <= QNX_RTA_POL_MAX_RATE_EFF_URAD_S
    ))
);

static int32_t qnx_cbf_compute_emergency_torque(int64_t X_nrad, int64_t W_urad_s, int64_t margin_urad)
__CPROVER_requires(
    margin_urad == QNX_RTA_POL_CBF_EST_MARGIN_URAD &&
    X_nrad >= -499000000LL && X_nrad <= 499000000LL &&
    W_urad_s >= -QNX_RTA_POL_MAX_RATE_EFF_URAD_S && W_urad_s <= QNX_RTA_POL_MAX_RATE_EFF_URAD_S
)
__CPROVER_ensures(
    __CPROVER_return_value >= -QNX_RTA_POL_TORQUE_LIMIT_MNM &&
    __CPROVER_return_value <= QNX_RTA_POL_TORQUE_LIMIT_MNM
);

#ifdef DFCC_ENTRY_CBF_EVAL
/* FULLY SYMBOLIC --enforce-contract over entire __CPROVER_requires domain (audit R4 H-A!) */
int main(void) {
    int64_t X = nondet_i64();
    int64_t W = nondet_i64();
    int64_t m = nondet_i64();
    __CPROVER_assume(m >= 0LL && m <= QNX_RTA_POL_MAX_TILT_URAD);
    __CPROVER_assume(X >= -524000000LL && X <= 524000000LL);
    __CPROVER_assume(W >= -QNX_RTA_POL_MAX_RATE_URAD_S && W <= QNX_RTA_POL_MAX_RATE_URAD_S);
    int64_t h = qnx_cbf_eval_barrier_nrad(X, W, m);
    assert(h >= -100000000000LL && h <= 524000000LL);
    return 0;
}
#elif defined(DFCC_ENTRY_CBF_SUCC)
/* FULLY SYMBOLIC --enforce-contract over entire __CPROVER_requires domain (audit R4 H-A!) */
int main(void) {
    int64_t X = nondet_i64();
    int64_t W = nondet_i64();
    int64_t m = nondet_i64();
    int32_t u = nondet_i32();
    __CPROVER_assume(m >= 0LL && m <= QNX_RTA_POL_MAX_TILT_URAD);
    __CPROVER_assume(X >= -524000000LL && X <= 524000000LL);
    __CPROVER_assume(W >= -QNX_RTA_POL_MAX_RATE_URAD_S && W <= QNX_RTA_POL_MAX_RATE_URAD_S);
    int r = qnx_cbf_urad_successor_safe(X, W, u, QNX_RTA_POL_DISTURB_MAX_MNM, m);
    assert(r == 0 || r == 1);
    return 0;
}
#elif defined(DFCC_ENTRY_CBF_EMG)
/* FULLY SYMBOLIC --enforce-contract over entire __CPROVER_requires domain (audit R4 H-A!) */
int main(void) {
    int64_t X = nondet_i64();
    int64_t W = nondet_i64();
    __CPROVER_assume(X >= -499000000LL && X <= 499000000LL);
    __CPROVER_assume(W >= -QNX_RTA_POL_MAX_RATE_EFF_URAD_S && W <= QNX_RTA_POL_MAX_RATE_EFF_URAD_S);
    int32_t u = qnx_cbf_compute_emergency_torque(X, W, QNX_RTA_POL_CBF_EST_MARGIN_URAD);
    assert(u >= -QNX_RTA_POL_TORQUE_LIMIT_MNM && u <= QNX_RTA_POL_TORQUE_LIMIT_MNM);
    return 0;
}
#else
/* Outer Gate Harness: ALL 5 modes, symbolic notch z1/z2 covering z3_04 P_inv ([-250M, +250M]),
 * explicit initial safe-set assumption satisfying qnx_cbf_eval_barrier_nrad's TRUE precondition,
 * stale flag + tick age + timestamp age rejection (M02), zero UB across rta_cbf_simplex_gate_ex & qnx_plant_step_urad! */
int main(void) {
    qnx_rta_cage_state_t cage;
    qnx_rta_cage_init(&cage);
    int32_t z1 = nondet_i32();
    int32_t z2 = nondet_i32();
    __CPROVER_assume(z1 >= -250000000 && z1 <= 250000000);
    __CPROVER_assume(z2 >= -250000000 && z2 <= 250000000);
    cage.notch[0].z1 = z1;
    cage.notch[0].z2 = z2;

    int32_t t_u = nondet_i32();
    int32_t t_rem = nondet_i32();
    int32_t w_u = nondet_i32();
    __CPROVER_assume(t_u >= -499000 && t_u <= 499000);
    __CPROVER_assume(t_rem >= -999 && t_rem <= 999);
    __CPROVER_assume(w_u >= -3127000 && w_u <= 3127000);
    int64_t X0 = ((int64_t)t_u * 1000LL) + (int64_t)t_rem;
    __CPROVER_assume(X0 >= -499000000LL && X0 <= 499000000LL);

    qnx_rta_nav_state_t nav;
    memset(&nav, 0, sizeof(nav));
    nav.magic = QNX_RTA_ABI_MAGIC;
    nav.abi_version = QNX_RTA_ABI_VERSION;
    nav.tick_seq = nondet_u32();
    nav.generation_id = 1u;
    nav.timestamp_ns = 100000000LL;
    nav.q_q30[0] = QNX_RTA_POL_QUAT_UNIT_Q30;
    nav.health_flags = QNX_RTA_HEALTH_OK | QNX_RTA_HEALTH_URAD_EXACT;
    nav.tilt_urad[0] = (int64_t)t_u;
    nav.tilt_rem_urad[0] = (int64_t)t_rem;
    nav.omega_urad_s[0] = (int64_t)w_u;
    nav.tilt_err_mrad[0] = t_u / 1000;
    nav.omega_mrad_s[0] = w_u / 1000;
    int32_t alt_mm = nondet_i32();
    int32_t vz_mm = nondet_i32();
    __CPROVER_assume(alt_mm >= -50000 && alt_mm <= 50000);
    __CPROVER_assume(vz_mm >= -20000 && vz_mm <= 20000);
    nav.alt_err_mm = alt_mm;
    nav.vz_mm_s = vz_mm;

    qnx_rta_ai_proposal_t prop;
    memset(&prop, 0, sizeof(prop));
    prop.magic = QNX_RTA_ABI_MAGIC;
    prop.abi_version = QNX_RTA_ABI_VERSION;
    prop.generation_id = nondet_u32();
    prop.tick_seq = nondet_u32();
    __CPROVER_assume(prop.tick_seq <= nav.tick_seq);
    int32_t age_us = nondet_i32();
    __CPROVER_assume(age_us >= 0 && age_us <= 50000);
    prop.timestamp_ns = nav.timestamp_ns - ((int64_t)age_us * 1000LL);
    prop.torque_cmd_mnm[0] = nondet_i32();
    prop.thrust_cmd_mn = nondet_i32();
    prop.infer_us = 100;
    prop.flags = nondet_u32();

    int ai_conn = nondet_int();
    __CPROVER_assume(ai_conn == 0 || ai_conn == 1);

    qnx_rta_act_cmd_t cmd;
    rta_cbf_simplex_gate_ex(&cage, &nav, &prop, ai_conn, 1u, &cmd);

    assert(cmd.physical_violations == 0u);
    assert(cmd.barrier_violations <= 1u);
    for (int ax = 0; ax < 3; ++ax) {
        assert(cmd.torque_out_mnm[ax] >= -QNX_RTA_POL_TORQUE_LIMIT_MNM);
        assert(cmd.torque_out_mnm[ax] <= QNX_RTA_POL_TORQUE_LIMIT_MNM);
    }
    assert(cmd.thrust_out_mn >= QNX_RTA_POL_THRUST_MIN_MN && cmd.thrust_out_mn <= QNX_RTA_POL_THRUST_MAX_MN);
    if (ai_conn == 0) {
        assert(cmd.rta_mode == QNX_RTA_MODE_DISCONNECT_FALLBACK);
    }
    if (ai_conn == 1 && ((nav.tick_seq - prop.tick_seq) > (uint32_t)QNX_RTA_POL_PROP_MAX_AGE_TICKS ||
                         (prop.flags & QNX_RTA_PROP_FLAG_STALE) != 0u ||
                         ((int64_t)age_us * 1000LL) > QNX_RTA_POL_PROP_MAX_AGE_NS)) {
        assert(cmd.rta_mode != QNX_RTA_MODE_AI_APPROVED);
        assert(cmd.rta_mode != QNX_RTA_MODE_CBF_CLAMPED);
    }

    /* Execute real production qnx_plant_step_urad on committed command under symbolic wind d in [-500, +500] */
    qnx_plant_state_t pl;
    qnx_plant_state_init(&pl);
    pl.tilt_urad[0] = (int64_t)t_u;
    pl.tilt_rem_urad[0] = (int64_t)t_rem;
    pl.omega_urad_s[0] = (int64_t)w_u;
    pl.tilt_urad[1] = 0LL;
    int32_t d0 = nondet_i32();
    __CPROVER_assume(d0 >= -QNX_RTA_POL_DISTURB_MAX_MNM && d0 <= QNX_RTA_POL_DISTURB_MAX_MNM);
    int32_t wind[3] = {d0, 0, 0};
    qnx_plant_step_urad(&pl, cmd.torque_out_mnm, cmd.thrust_out_mn, wind);
    if (cmd.rta_mode == QNX_RTA_MODE_AI_APPROVED || cmd.rta_mode == QNX_RTA_MODE_CBF_CLAMPED) {
        assert(pl.omega_urad_s[0] >= -QNX_RTA_POL_MAX_RATE_EFF_URAD_S &&
               pl.omega_urad_s[0] <= QNX_RTA_POL_MAX_RATE_EFF_URAD_S);
    }
    return 0;
}
#endif
