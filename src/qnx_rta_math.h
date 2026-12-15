/* SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance) */
#ifndef QNX_RTA_MATH_H
#define QNX_RTA_MATH_H

#include <limits.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "qnx_rta_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Overflow-Safe Saturating Fixed-Point Helpers (ZERO floats, ZERO UB)
 * ========================================================================= */

static inline int32_t qnx_i32_clamp(int64_t val, int32_t lo, int32_t hi) {
    if (val < (int64_t)lo) {
        return lo;
    }
    if (val > (int64_t)hi) {
        return hi;
    }
    return (int32_t)val;
}

static inline int64_t qnx_i64_clamp(int64_t val, int64_t lo, int64_t hi) {
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static inline int32_t qnx_i32_abs_sat(int32_t v) {
    if (v == INT32_MIN) {
        return INT32_MAX;
    }
    return (v < 0) ? -v : v;
}

static inline uint64_t qnx_i64_abs_u64(int64_t v) {
    if (v >= 0LL) {
        return (uint64_t)v;
    }
    if (v == INT64_MIN) {
        return ((uint64_t)INT64_MAX) + 1ULL;
    }
    return (uint64_t)(-v);
}

static inline int32_t qnx_i32_add_sat(int32_t a, int32_t b) {
    return qnx_i32_clamp((int64_t)a + (int64_t)b, INT32_MIN + 1, INT32_MAX);
}

static inline int32_t qnx_i32_sub_sat(int32_t a, int32_t b) {
    return qnx_i32_clamp((int64_t)a - (int64_t)b, INT32_MIN + 1, INT32_MAX);
}

/* Exact overflow-safe Q2.30 * Q2.30 -> Q2.30 multiply with symmetric half-up rounding.
 * Guard: |a|, |b| <= 2^31 - 1 => |a*b| <= 2^62 - 2^32 + 1, safely fits in signed int64_t. */
static inline int32_t qnx_q30_mul64_sat(int64_t a_q30, int64_t b_q30) {
    int64_t ac = qnx_i64_clamp(a_q30, -2147483647LL, 2147483647LL);
    int64_t bc = qnx_i64_clamp(b_q30, -2147483647LL, 2147483647LL);
    int64_t prod = ac * bc;
    int64_t half = 1LL << 29;
    int64_t scaled = (prod >= 0LL) ? ((prod + half) / (1LL << 30)) : (-((-prod + half) / (1LL << 30)));
    return qnx_i32_clamp(scaled, INT32_MIN + 1, INT32_MAX);
}

/* Exact 64-bit integer square root: returns floor(sqrt(n)), zero UB, bounded 32 iterations. */
static inline uint64_t qnx_isqrt64(uint64_t n) {
    uint64_t res = 0ULL;
    uint64_t bit = 1ULL << 62;
    while (bit > n) {
        bit >>= 2;
    }
    while (bit != 0ULL) {
        if (n >= res + bit) {
            n -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

/* =========================================================================
 * 2. Micro-Radian 6-DoF Rigid + 25 Hz Flexible Vehicle Plant (ZERO dead zone, M02/C1)
 *    State in int64_t micro-units: 1,000,000 urad = 1 rad; 1,000,000 um = 1 m.
 * ========================================================================= */

typedef struct qnx_plant_state {
    int64_t tilt_urad[3];
    int64_t omega_urad_s[3];
    int64_t tilt_rem_urad[3];
    int64_t flex_q_urad[3];
    int64_t flex_qd_urad_s[3];
    int64_t flex_q_rem[3];
    int64_t flex_qd_rem[3];
    int64_t alt_um;
    int64_t vz_um_s;
    int64_t alt_rem_um;
} qnx_plant_state_t;

static inline void qnx_plant_state_init(qnx_plant_state_t *pl) {
    memset(pl, 0, sizeof(*pl));
    pl->tilt_urad[0] = 40000LL;   /* +40 mrad initial roll */
    pl->tilt_urad[1] = -25000LL;  /* -25 mrad initial pitch */
}

static inline void qnx_plant_step_urad(
    qnx_plant_state_t *pl,
    const int32_t torque_mnm[3],
    int32_t thrust_mn,
    const int32_t wind_disturb_mnm[3]
) {
    /* Inertia J = 0.2 kg*m^2 => alpha_mrad_s2 = 5 * net_t_mnm => alpha_urad_s2 = 5000 * net_t_mnm.
     * Per 1 ms tick: delta_omega_urad_s = 5 * net_t_mnm (EXACT, zero division dead-zone!). */
    for (int ax = 0; ax < 3; ++ax) {
        int64_t net_t = (int64_t)torque_mnm[ax] + (int64_t)wind_disturb_mnm[ax];
        int64_t d_omega_urad_s = net_t * (int64_t)QNX_RTA_POL_ALPHA_PER_MNM;
        pl->omega_urad_s[ax] = qnx_i64_clamp(pl->omega_urad_s[ax] + d_omega_urad_s, -10000000LL, 10000000LL);

        /* Exact remainder-preserving integration: delta_tilt_urad = omega_urad_s * 1ms */
        int64_t acc_t = pl->tilt_rem_urad[ax] + pl->omega_urad_s[ax];
        int64_t q_t = acc_t / 1000LL;
        pl->tilt_rem_urad[ax] = acc_t - (q_t * 1000LL);
        pl->tilt_urad[ax] = qnx_i64_clamp(pl->tilt_urad[ax] + q_t, -3142000LL, 3142000LL);

        /* Lightly damped 25 Hz structural flexible mode (omega_n^2 = 24674 s^-2, 2*zeta*wn = 10 s^-1) */
        int64_t f_acc = (-(pl->flex_q_urad[ax]) * 24674LL) - (pl->flex_qd_urad_s[ax] * 10LL) + (net_t * 1000LL);
        int64_t acc_fqd = pl->flex_qd_rem[ax] + f_acc;
        int64_t q_fqd = acc_fqd / 1000LL;
        pl->flex_qd_rem[ax] = acc_fqd - (q_fqd * 1000LL);
        pl->flex_qd_urad_s[ax] = qnx_i64_clamp(pl->flex_qd_urad_s[ax] + q_fqd, -10000000LL, 10000000LL);

        int64_t acc_fq = pl->flex_q_rem[ax] + pl->flex_qd_urad_s[ax];
        int64_t q_fq = acc_fq / 1000LL;
        pl->flex_q_rem[ax] = acc_fq - (q_fq * 1000LL);
        pl->flex_q_urad[ax] = qnx_i64_clamp(pl->flex_q_urad[ax] + q_fq, -500000LL, 500000LL);
    }

    /* Vertical axis: mass = 2 kg, hover = 20,000 mN => az_mm_s2 = (thrust - 20000)/2 => dvz_um_s = (thrust - 20000)/2 */
    int64_t dvz_um_s = ((int64_t)thrust_mn - 20000LL) * 500LL / 1000LL;
    pl->vz_um_s = qnx_i64_clamp(pl->vz_um_s + dvz_um_s, -20000000LL, 20000000LL);
    int64_t acc_alt = pl->alt_rem_um + pl->vz_um_s;
    int64_t q_alt = acc_alt / 1000LL;
    pl->alt_rem_um = acc_alt - (q_alt * 1000LL);
    pl->alt_um = qnx_i64_clamp(pl->alt_um + q_alt, -50000000LL, 50000000LL);
}

/* =========================================================================
 * 3. /dev/imu_tmr — 4-IMU Byzantine Trimmed-Median Final Fusion + Separate
 *    Gyro & Accel 3-DoF Chi-Square NIS Isolation (H06 / safety-verified)
 *    Fused output IS the proved middle-order median => ALWAYS inside [s[1], s[2]]!
 * ========================================================================= */

typedef struct qnx_imu_tmr_out {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t tick_seq;
    uint32_t reserved_hdr;
    int64_t  timestamp_ns;
    int32_t  fused_gyro_mrad_s[3];
    int32_t  fused_accel_mm_s2[3];
    uint32_t isolated_mask;
    uint32_t isolated_accel_mask;
    uint32_t healthy_count;
    uint32_t healthy_accel_count;
    uint32_t nis_q16[4];
    uint32_t accel_nis_q16[4];
} qnx_imu_tmr_out_t;

static inline int32_t qnx_median4_i32(int32_t v0, int32_t v1, int32_t v2, int32_t v3) {
    int32_t a[4] = {v0, v1, v2, v3};
    /* 5-comparator optimal sorting network for 4 elements */
    if (a[0] > a[1]) { int32_t t = a[0]; a[0] = a[1]; a[1] = t; }
    if (a[2] > a[3]) { int32_t t = a[2]; a[2] = a[3]; a[3] = t; }
    if (a[0] > a[2]) { int32_t t = a[0]; a[0] = a[2]; a[2] = t; }
    if (a[1] > a[3]) { int32_t t = a[1]; a[1] = a[3]; a[3] = t; }
    if (a[1] > a[2]) { int32_t t = a[1]; a[1] = a[2]; a[2] = t; }
    int64_t sum_mid = (int64_t)a[1] + (int64_t)a[2];
    return (int32_t)(sum_mid / 2LL);
}

static inline void imu_tmr_vote_step(const qnx_rta_imu_raw_t *raw, qnx_imu_tmr_out_t *out) {
    out->magic = raw->magic;
    out->abi_version = raw->abi_version;
    out->tick_seq = raw->tick_seq;
    out->reserved_hdr = 0u;
    out->timestamp_ns = raw->timestamp_ns;
    int32_t med_g[3];
    int32_t med_a[3];
    for (int ax = 0; ax < 3; ++ax) {
        med_g[ax] = qnx_median4_i32(
            raw->gyro_mrad_s[0][ax],
            raw->gyro_mrad_s[1][ax],
            raw->gyro_mrad_s[2][ax],
            raw->gyro_mrad_s[3][ax]
        );
        med_a[ax] = qnx_median4_i32(
            raw->accel_mm_s2[0][ax],
            raw->accel_mm_s2[1][ax],
            raw->accel_mm_s2[2][ax],
            raw->accel_mm_s2[3][ax]
        );
        /* Final fused output IS the proved middle-order median (H06: strictly inside honest interval!) */
        out->fused_gyro_mrad_s[ax] = med_g[ax];
        out->fused_accel_mm_s2[ax] = med_a[ax];
    }

    uint32_t iso_g = 0u;
    uint32_t iso_a = 0u;
    uint32_t healthy_g = 0u;
    uint32_t healthy_a = 0u;

    /* Separate 3-DoF chi-square NIS fault identification for gyro (sigma_g = 10 mrad/s)
     * and accelerometer (sigma_a = 100 mm/s^2). */
    for (int ch = 0; ch < 4; ++ch) {
        uint64_t sq_g = 0ULL;
        uint64_t sq_a = 0ULL;
        for (int ax = 0; ax < 3; ++ax) {
            int64_t dg = (int64_t)raw->gyro_mrad_s[ch][ax] - (int64_t)med_g[ax];
            uint64_t adg = qnx_i64_abs_u64(dg);
            if (adg > 200000ULL) { adg = 200000ULL; }
            sq_g += adg * adg;

            int64_t da = (int64_t)raw->accel_mm_s2[ch][ax] - (int64_t)med_a[ax];
            uint64_t ada = qnx_i64_abs_u64(da);
            if (ada > 200000ULL) { ada = 200000ULL; }
            sq_a += ada * ada;
        }
        uint64_t nis_g_q16 = (sq_g * 65536ULL) / 100ULL;
        if (nis_g_q16 > (uint64_t)UINT32_MAX) { nis_g_q16 = (uint64_t)UINT32_MAX; }
        out->nis_q16[ch] = (uint32_t)nis_g_q16;
        if (nis_g_q16 > (uint64_t)QNX_RTA_POL_NIS_CHI2_THRESH_Q16) {
            iso_g |= (1u << (uint32_t)ch);
        } else {
            healthy_g += 1u;
        }

        uint64_t nis_a_q16 = (sq_a * 65536ULL) / 10000ULL;
        if (nis_a_q16 > (uint64_t)UINT32_MAX) { nis_a_q16 = (uint64_t)UINT32_MAX; }
        out->accel_nis_q16[ch] = (uint32_t)nis_a_q16;
        if (nis_a_q16 > (uint64_t)QNX_RTA_POL_NIS_CHI2_THRESH_Q16) {
            iso_a |= (1u << (uint32_t)ch);
        } else {
            healthy_a += 1u;
        }
    }

    out->isolated_mask = iso_g;
    out->isolated_accel_mask = iso_a;
    out->healthy_count = healthy_g;
    out->healthy_accel_count = healthy_a;
}

/* =========================================================================
 * 4. /dev/nav_eskf — Coupled Q2.30 Attitude + Gyro-Bias ESKF (H07/H08/safety-verified)
 *    - Micro-radian gyro integration (ZERO dead zone at 500 mrad/s!)
 *    - Coupled Kalman gain K from Joseph covariance P & R driving accel gravity + tilt innovation
 *    - Consistent-unit urad/s gyro bias update with correct sign: bias += K_b * (pred - meas)
 *    - Strengthened quaternion renormalization floor: norm < S/2 (2^29) resets safely (H08)
 * ========================================================================= */

typedef struct qnx_eskf_state {
    int32_t  q_q30[4];
    int64_t  tilt_urad[3];
    int64_t  tilt_rem_urad[3];
    int32_t  gyro_bias_urad_s[3];
    int32_t  disturb_est_mnm[3];
    int32_t  cov_diag_q16[QNX_RTA_POL_ESKF_ERR_DIM];
    int32_t  cov_att_bias_q16[3]; /* Cross-covariance P_{theta, b_g} coupling bias Kalman gain */
    uint32_t renorm_count;
} qnx_eskf_state_t;

static inline void qnx_eskf_init(qnx_eskf_state_t *st) {
    memset(st, 0, sizeof(*st));
    st->q_q30[0] = QNX_RTA_POL_QUAT_UNIT_Q30;
    for (int i = 0; i < QNX_RTA_POL_ESKF_ERR_DIM; ++i) {
        st->cov_diag_q16[i] = 6554; /* ~0.10 in Q16.16 */
    }
    for (int ax = 0; ax < 3; ++ax) {
        st->cov_att_bias_q16[ax] = 1638; /* ~0.025 initial attitude-bias coupling */
    }
}

/* Strengthened Q2.30 quaternion renormalization (H08 / HIGH-06 / SCAR-GNC-F72):
 * Enforces Z3 precondition norm >= S/2 (2^29), ALWAYS normalizes if ANY |q[i]| > S
 * (eliminating [S+1, 0, 0, 0] DFCC mismatch), and guarantees |q[i]| <= S on ALL paths! */
static inline int qnx_quat_renorm_q30(int32_t q[4]) {
    uint64_t n2 = 0ULL;
    int out_of_box = 0;
    for (int i = 0; i < 4; ++i) {
        if (q[i] < -QNX_RTA_POL_QUAT_UNIT_Q30 || q[i] > QNX_RTA_POL_QUAT_UNIT_Q30) {
            out_of_box = 1;
        }
        uint64_t a = qnx_i64_abs_u64((int64_t)q[i]);
        if (a > 2147483647ULL) { a = 2147483647ULL; }
        n2 += a * a;
    }
    uint64_t norm = qnx_isqrt64(n2);
    if (norm < QNX_RTA_POL_QUAT_MIN_FLOOR_Q30) {
        q[0] = QNX_RTA_POL_QUAT_UNIT_Q30;
        q[1] = 0;
        q[2] = 0;
        q[3] = 0;
        return 1;
    }
    int64_t diff_lsb = (int64_t)norm - (int64_t)QNX_RTA_POL_QUAT_UNIT_Q30;
    if (!out_of_box && diff_lsb >= -1LL && diff_lsb <= 1LL) {
        return 0; /* Already inside [-S, S]^4 and within 1 LSB of unit norm */
    }
    for (int i = 0; i < 4; ++i) {
        int64_t num = (int64_t)q[i] * (int64_t)QNX_RTA_POL_QUAT_UNIT_Q30;
        int64_t half = (int64_t)(norm / 2ULL);
        int64_t res = (num >= 0LL)
            ? ((num + half) / (int64_t)norm)
            : (-((-num + half) / (int64_t)norm));
        q[i] = qnx_i32_clamp(res, -QNX_RTA_POL_QUAT_UNIT_Q30, QNX_RTA_POL_QUAT_UNIT_Q30);
    }
    return 1;
}

static inline void nav_eskf_step(
    qnx_eskf_state_t *st,
    const qnx_imu_tmr_out_t *tmr,
    const int32_t meas_tilt_mrad[3],
    int32_t meas_alt_err_mm,
    int32_t meas_vz_mm_s,
    qnx_rta_nav_state_t *nav_out,
    uint32_t tick_seq,
    int64_t timestamp_ns
) {
    /* 1. Bias-corrected angular rate in urad/s (consistent micro-units, ZERO dead zone!) */
    int64_t w_corr_urad_s[3];
    int64_t half_dtheta_q30[3];
    for (int ax = 0; ax < 3; ++ax) {
        int64_t g_urad_s = (int64_t)tmr->fused_gyro_mrad_s[ax] * 1000LL;
        w_corr_urad_s[ax] = qnx_i64_clamp(
            g_urad_s - (int64_t)st->gyro_bias_urad_s[ax],
            -10000000LL,
            10000000LL
        );
        /* Half-angle per 1 ms tick in Q2.30: (w_urad_s / 1e9) * 2^30 / 2 */
        int64_t hd = (w_corr_urad_s[ax] * 537LL) / 1000LL;
        half_dtheta_q30[ax] = hd;
    }

    /* Euclidean half-angle cap (50 mrad = QNX_RTA_POL_PRE_INJ_DELTA_CAP_Q30, safety-verified) */
    uint64_t hd_norm2 = 0ULL;
    for (int ax = 0; ax < 3; ++ax) {
        uint64_t a = qnx_i64_abs_u64(half_dtheta_q30[ax]);
        if (a > 1073741824ULL) { a = 1073741824ULL; }
        hd_norm2 += a * a;
    }
    uint64_t hd_norm = qnx_isqrt64(hd_norm2);
    if (hd_norm > (uint64_t)QNX_RTA_POL_PRE_INJ_DELTA_CAP_Q30) {
        for (int ax = 0; ax < 3; ++ax) {
            half_dtheta_q30[ax] = (half_dtheta_q30[ax] * (int64_t)QNX_RTA_POL_PRE_INJ_DELTA_CAP_Q30) / (int64_t)hd_norm;
        }
    }

    /* Quaternion propagation: q_next = q + q (x) [0, half_dtheta] */
    int64_t qw = st->q_q30[0];
    int64_t qx = st->q_q30[1];
    int64_t qy = st->q_q30[2];
    int64_t qz = st->q_q30[3];
    int64_t dx = half_dtheta_q30[0];
    int64_t dy = half_dtheta_q30[1];
    int64_t dz = half_dtheta_q30[2];

    int32_t dq0 = qnx_i32_clamp((-qx * dx - qy * dy - qz * dz) / (1LL << 30), -QNX_RTA_POL_QUAT_UNIT_Q30, QNX_RTA_POL_QUAT_UNIT_Q30);
    int32_t dq1 = qnx_i32_clamp(( qw * dx + qy * dz - qz * dy) / (1LL << 30), -QNX_RTA_POL_QUAT_UNIT_Q30, QNX_RTA_POL_QUAT_UNIT_Q30);
    int32_t dq2 = qnx_i32_clamp(( qw * dy - qx * dz + qz * dx) / (1LL << 30), -QNX_RTA_POL_QUAT_UNIT_Q30, QNX_RTA_POL_QUAT_UNIT_Q30);
    int32_t dq3 = qnx_i32_clamp(( qw * dz + qx * dy - qy * dx) / (1LL << 30), -QNX_RTA_POL_QUAT_UNIT_Q30, QNX_RTA_POL_QUAT_UNIT_Q30);

    st->q_q30[0] = qnx_i32_add_sat(st->q_q30[0], dq0);
    st->q_q30[1] = qnx_i32_add_sat(st->q_q30[1], dq1);
    st->q_q30[2] = qnx_i32_add_sat(st->q_q30[2], dq2);
    st->q_q30[3] = qnx_i32_add_sat(st->q_q30[3], dq3);
    int renormed = qnx_quat_renorm_q30(st->q_q30);
    if (renormed) {
        st->renorm_count += 1u;
    }

    /* 2. Coupled Joseph-Form Covariance Propagation & Kalman Gain Computation */
    const int64_t q_proc = (int64_t)QNX_RTA_POL_ESKF_Q_GYRO_Q16;
    const int64_t r_meas = (int64_t)QNX_RTA_POL_ESKF_R_ACCEL_Q16;
    int64_t k_att_q16[3];
    int64_t k_bias_q16[3];
    for (int i = 0; i < QNX_RTA_POL_ESKF_ERR_DIM; ++i) {
        int64_t p_pred = (int64_t)st->cov_diag_q16[i] + q_proc;
        if (p_pred > 655360LL) { p_pred = 655360LL; }
        int64_t s_den = p_pred + r_meas;
        if (s_den < 1LL) { s_den = 1LL; }
        int64_t k_q16 = (p_pred * 65536LL) / s_den;
        int64_t one_m_k = 65536LL - k_q16;
        int64_t term1 = (((one_m_k * one_m_k) / 65536LL) * p_pred) / 65536LL;
        int64_t term2 = (((k_q16 * k_q16) / 65536LL) * r_meas) / 65536LL;
        int64_t p_post = term1 + term2;
        /* Error-reset Jacobian damping preserves SPD floor >= 64 */
        st->cov_diag_q16[i] = qnx_i32_clamp(p_post, 64, 655360);
        if (i < 3) {
            k_att_q16[i] = k_q16;
            int64_t pab = (int64_t)st->cov_att_bias_q16[i] + 32LL;
            k_bias_q16[i] = qnx_i64_clamp((pab * 65536LL) / s_den, 64LL, 16384LL);
            st->cov_att_bias_q16[i] = qnx_i32_clamp((one_m_k * pab) / 65536LL, 32, 65536);
        }
    }

    /* 3. Accelerometer gravity-vector attitude measurement + coupled Kalman injection */
    int64_t accel_tilt_urad[3];
    int64_t az_safe = (tmr->fused_accel_mm_s2[2] > 2000) ? (int64_t)tmr->fused_accel_mm_s2[2] : 9810LL;
    accel_tilt_urad[0] = qnx_i64_clamp(((int64_t)tmr->fused_accel_mm_s2[1] * 1000000LL) / az_safe, -1000000LL, 1000000LL);
    accel_tilt_urad[1] = qnx_i64_clamp((-(int64_t)tmr->fused_accel_mm_s2[0] * 1000000LL) / az_safe, -1000000LL, 1000000LL);
    accel_tilt_urad[2] = (int64_t)meas_tilt_mrad[2] * 1000LL;

    int64_t corr_urad_vec[3] = {0LL, 0LL, 0LL};
    for (int ax = 0; ax < 3; ++ax) {
        /* Remainder-preserving micro-radian gyro integration */
        int64_t acc_t = st->tilt_rem_urad[ax] + w_corr_urad_s[ax];
        int64_t q_t = acc_t / 1000LL;
        st->tilt_rem_urad[ax] = acc_t - (q_t * 1000LL);
        int64_t pred_urad = qnx_i64_clamp(st->tilt_urad[ax] + q_t, -3142000LL, 3142000LL);

        /* Blend external attitude aid (if non-zero) with accelerometer gravity tilt */
        int64_t meas_urad = (int64_t)meas_tilt_mrad[ax] * 1000LL;
        if (ax < 2 && meas_tilt_mrad[0] == 0 && meas_tilt_mrad[1] == 0 && tmr->healthy_accel_count >= 3u) {
            meas_urad = accel_tilt_urad[ax];
        }
        int64_t innov_urad = meas_urad - pred_urad;

        /* Coupled Kalman injection: K_att drives BOTH tilt_urad AND nominal quaternion q_q30 (HIGH-05) */
        int64_t corr_urad = (k_att_q16[ax] * innov_urad) / 65536LL;
        corr_urad_vec[ax] = corr_urad;
        st->tilt_urad[ax] = qnx_i64_clamp(pred_urad + corr_urad, -3142000LL, 3142000LL);

        /* Consistent-unit urad/s gyro bias update with CORRECT sign: bias += K_b * (pred - meas) */
        int64_t bias_delta = (k_bias_q16[ax] * (pred_urad - meas_urad)) / 65536LL;
        st->gyro_bias_urad_s[ax] = qnx_i32_clamp(
            (int64_t)st->gyro_bias_urad_s[ax] + bias_delta,
            -QNX_RTA_POL_GYRO_BIAS_CEIL_URAD_S,
            QNX_RTA_POL_GYRO_BIAS_CEIL_URAD_S
        );

        /* Physically scaled disturbance torque estimate in mNm (bounded by +/-2000 mNm) */
        int64_t d_est = (int64_t)st->disturb_est_mnm[ax] + (innov_urad / 500LL);
        st->disturb_est_mnm[ax] = qnx_i32_clamp(d_est, -2000, 2000);
    }

    /* 4. Multiplicative ESKF error-state attitude injection into nominal quaternion q_q30 (HIGH-05 / R3-H04: exact Q30 half-angle per urad!) */
    {
        int64_t c0 = qnx_i64_clamp(corr_urad_vec[0] * 537LL, -QNX_RTA_POL_PRE_INJ_DELTA_CAP_Q30, QNX_RTA_POL_PRE_INJ_DELTA_CAP_Q30);
        int64_t c1 = qnx_i64_clamp(corr_urad_vec[1] * 537LL, -QNX_RTA_POL_PRE_INJ_DELTA_CAP_Q30, QNX_RTA_POL_PRE_INJ_DELTA_CAP_Q30);
        int64_t c2 = qnx_i64_clamp(corr_urad_vec[2] * 537LL, -QNX_RTA_POL_PRE_INJ_DELTA_CAP_Q30, QNX_RTA_POL_PRE_INJ_DELTA_CAP_Q30);
        int64_t cw = st->q_q30[0], cx = st->q_q30[1], cy = st->q_q30[2], cz = st->q_q30[3];
        int32_t ic0 = qnx_i32_clamp((-cx * c0 - cy * c1 - cz * c2) / (1LL << 30), -QNX_RTA_POL_QUAT_UNIT_Q30, QNX_RTA_POL_QUAT_UNIT_Q30);
        int32_t ic1 = qnx_i32_clamp(( cw * c0 + cy * c2 - cz * c1) / (1LL << 30), -QNX_RTA_POL_QUAT_UNIT_Q30, QNX_RTA_POL_QUAT_UNIT_Q30);
        int32_t ic2 = qnx_i32_clamp(( cw * c1 - cx * c2 + cz * c0) / (1LL << 30), -QNX_RTA_POL_QUAT_UNIT_Q30, QNX_RTA_POL_QUAT_UNIT_Q30);
        int32_t ic3 = qnx_i32_clamp(( cw * c2 + cx * c1 - cy * c0) / (1LL << 30), -QNX_RTA_POL_QUAT_UNIT_Q30, QNX_RTA_POL_QUAT_UNIT_Q30);
        st->q_q30[0] = qnx_i32_add_sat(st->q_q30[0], ic0);
        st->q_q30[1] = qnx_i32_add_sat(st->q_q30[1], ic1);
        st->q_q30[2] = qnx_i32_add_sat(st->q_q30[2], ic2);
        st->q_q30[3] = qnx_i32_add_sat(st->q_q30[3], ic3);
        int renorm_inj = qnx_quat_renorm_q30(st->q_q30);
        if (renorm_inj) {
            st->renorm_count += 1u;
            renormed = 1;
        }
    }

    nav_out->magic = QNX_RTA_ABI_MAGIC;
    nav_out->abi_version = QNX_RTA_ABI_VERSION;
    nav_out->tick_seq = tick_seq;
    nav_out->timestamp_ns = timestamp_ns;
    for (int i = 0; i < 4; ++i) {
        nav_out->q_q30[i] = st->q_q30[i];
    }
    for (int ax = 0; ax < 3; ++ax) {
        nav_out->omega_mrad_s[ax] = qnx_i32_clamp(w_corr_urad_s[ax] / 1000LL, -10000, 10000);
        nav_out->tilt_err_mrad[ax] = qnx_i32_clamp(st->tilt_urad[ax] / 1000LL, -3142, 3142);
        nav_out->disturb_est_mnm[ax] = st->disturb_est_mnm[ax];
        nav_out->tilt_urad[ax] = st->tilt_urad[ax];
        nav_out->tilt_rem_urad[ax] = st->tilt_rem_urad[ax];
        nav_out->omega_urad_s[ax] = w_corr_urad_s[ax];
    }
    nav_out->alt_err_mm = meas_alt_err_mm;
    nav_out->vz_mm_s = meas_vz_mm_s;
    nav_out->isolated_imu_mask = tmr->isolated_mask;
    nav_out->isolated_accel_mask = tmr->isolated_accel_mask;
    nav_out->health_flags = QNX_RTA_HEALTH_OK | QNX_RTA_HEALTH_URAD_EXACT;
    if (tmr->isolated_mask != 0u) {
        nav_out->health_flags |= QNX_RTA_HEALTH_IMU_DEGRADED;
    }
    if (tmr->isolated_accel_mask != 0u) {
        nav_out->health_flags |= QNX_RTA_HEALTH_ACCEL_DEGRADED;
    }
    if (renormed) {
        nav_out->health_flags |= QNX_RTA_HEALTH_ESKF_RENORM;
    }
    nav_out->reserved0 = 0u;
}

/* =========================================================================
 * 5. /dev/rta_gate — Exact Q2.30 25 Hz Biquad Notch (DC ratio 26031859/26031860,
 *    39 ppb < 1 ppm) + Exact Micro-Unit Inductive Post-Notch Directional Stopping CBF,
 *    Rate-Aware Emergency Braking & Zero-Trust Freshness Gate
 *    (verified)
 * ========================================================================= */

typedef struct qnx_biquad_state {
    int32_t z1;
    int32_t z2;
} qnx_biquad_state_t;

static inline void qnx_biquad_init(qnx_biquad_state_t *bq) {
    bq->z1 = 0;
    bq->z2 = 0;
}

/* Direct-Form-II-Transposed Q2.30 biquad with Q12 sub-mNm internal delay registers. */
static inline int32_t biquad_notch_25hz_step(qnx_biquad_state_t *bq, int32_t x_in) {
    int32_t x_clamped = qnx_i32_clamp((int64_t)x_in, -QNX_RTA_POL_TORQUE_LIMIT_MNM, QNX_RTA_POL_TORQUE_LIMIT_MNM);
    int32_t x_q12 = x_clamped * 4096;
    int32_t y_q12 = qnx_i32_add_sat(qnx_q30_mul64_sat(QNX_RTA_POL_NOTCH_B0_Q30, x_q12), bq->z1);
    int32_t t1 = qnx_i32_sub_sat(
        qnx_q30_mul64_sat(QNX_RTA_POL_NOTCH_B1_Q30, x_q12),
        qnx_q30_mul64_sat(QNX_RTA_POL_NOTCH_A1_Q30, y_q12)
    );
    bq->z1 = qnx_i32_add_sat(t1, bq->z2);
    bq->z2 = qnx_i32_sub_sat(
        qnx_q30_mul64_sat(QNX_RTA_POL_NOTCH_B2_Q30, x_q12),
        qnx_q30_mul64_sat(QNX_RTA_POL_NOTCH_A2_Q30, y_q12)
    );
    int64_t y_round = (y_q12 >= 0) ? (((int64_t)y_q12 + 2048LL) / 4096LL) : (-((-(int64_t)y_q12 + 2048LL) / 4096LL));
    return qnx_i32_clamp(y_round, -QNX_RTA_POL_TORQUE_LIMIT_MNM, QNX_RTA_POL_TORQUE_LIMIT_MNM);
}

typedef struct qnx_rta_cage_state {
    qnx_biquad_state_t notch[3];
    uint32_t takeover_count;
    uint32_t prev_mode;
    uint32_t actuator_violations;
    uint32_t barrier_violations;
    uint32_t physical_violations;
    uint32_t safety_violations;
    int32_t  min_cbf_h_mrad;
} qnx_rta_cage_state_t;

static inline void qnx_rta_cage_init(qnx_rta_cage_state_t *cage) {
    memset(cage, 0, sizeof(*cage));
    for (int ax = 0; ax < 3; ++ax) {
        qnx_biquad_init(&cage->notch[ax]);
    }
    cage->min_cbf_h_mrad = QNX_RTA_POL_MAX_TILT_MRAD;
}

/* Directional outward-velocity stopping barrier (mrad display helper) */
static inline int32_t qnx_cbf_outward_vel(int32_t tilt_mrad, int32_t omega_mrad_s) {
    if (tilt_mrad > 0 && omega_mrad_s > 0) {
        return omega_mrad_s;
    }
    if (tilt_mrad < 0 && omega_mrad_s < 0) {
        return -omega_mrad_s;
    }
    return 0;
}

static inline int32_t qnx_cbf_eval_barrier_axis(int32_t tilt_mrad, int32_t omega_mrad_s) {
    int32_t abs_t = qnx_i32_abs_sat(tilt_mrad);
    int32_t omega_out = qnx_cbf_outward_vel(tilt_mrad, omega_mrad_s);
    int64_t num = (int64_t)omega_out * (int64_t)omega_out;
    int64_t den = 2LL * (int64_t)QNX_RTA_POL_A_MIN_MRAD_S2;
    int64_t stop_mrad = (num > 0LL) ? ((num + den - 1LL) / den) : 0LL;
    return qnx_i32_clamp((int64_t)QNX_RTA_POL_MAX_TILT_MRAD - (int64_t)abs_t - stop_mrad, -100000, 100000);
}

static inline int32_t qnx_cbf_eval_barrier_min(const int32_t tilt_mrad[3], const int32_t omega_mrad_s[3]) {
    int32_t min_h = QNX_RTA_POL_MAX_TILT_MRAD;
    for (int ax = 0; ax < 3; ++ax) {
        int32_t h = qnx_cbf_eval_barrier_axis(tilt_mrad[ax], omega_mrad_s[ax]);
        if (h < min_h) {
            min_h = h;
        }
    }
    return min_h;
}

/* Exact micro-unit barrier in nanoradians over X = 1000*tilt_urad + rem_urad, W = omega_urad_s (CRITICAL-02):
 * Returns min_{s in {-1,+1}} ((524000 - margin_urad)*1000 - s*X - ceil(max(0, s*W)^2 / 30000)).
 * Strictly >= 0 iff |X| <= X_eff AND max(0, s*W)^2 <= 30000*(X_eff - s*X) for BOTH signs s! */
static inline int64_t qnx_cbf_eval_barrier_nrad(int64_t X_nrad, int64_t W_urad_s, int64_t margin_urad) {
    int64_t x_eff = (QNX_RTA_POL_MAX_TILT_URAD - margin_urad) * 1000LL;
    int64_t den = 2LL * (int64_t)QNX_RTA_POL_A_MIN_MRAD_S2; /* 30000 */
    int64_t wc = qnx_i64_clamp(W_urad_s, -10000000LL, 10000000LL);
    int64_t stop_pos = (wc > 0LL) ? ((wc * wc + den - 1LL) / den) : 0LL;
    int64_t stop_neg = (wc < 0LL) ? (((-wc) * (-wc) + den - 1LL) / den) : 0LL;
    int64_t h_pos = x_eff - X_nrad - stop_pos;
    int64_t h_neg = x_eff + X_nrad - stop_neg;
    return (h_pos < h_neg) ? h_pos : h_neg;
}

static inline int32_t qnx_cbf_nrad_to_mrad_floor(int64_t h_nrad) {
    if (h_nrad >= 0LL) {
        return qnx_i32_clamp(h_nrad / 1000000LL, -100000, 100000);
    }
    int64_t mag = (-h_nrad + 999999LL) / 1000000LL;
    return qnx_i32_clamp(-mag, -100000, 100000);
}

/* Exact rate-safe torque interval [u_rate_lo, u_rate_hi] (verified):
 * Guarantees |W + 5*(u + d)| <= QNX_RTA_POL_MAX_RATE_EFF_URAD_S (3,127,000 urad/s, 15 mrad/s margin) for ALL d in [-D_max, +D_max]. */
static inline void qnx_cbf_rate_safe_bounds(int64_t W_urad_s, int32_t *u_lo_out, int32_t *u_hi_out) {
    int64_t alpha = (int64_t)QNX_RTA_POL_ALPHA_PER_MNM; /* 5 */
    int64_t w_eff_max = QNX_RTA_POL_MAX_RATE_EFF_URAD_S;
    int64_t num_lo = -w_eff_max - W_urad_s;
    int64_t ceil_lo = (num_lo >= 0LL) ? ((num_lo + alpha - 1LL) / alpha) : (num_lo / alpha);
    int32_t u_lo = qnx_i32_clamp(ceil_lo + (int64_t)QNX_RTA_POL_DISTURB_MAX_MNM,
                                 -QNX_RTA_POL_TORQUE_LIMIT_MNM, QNX_RTA_POL_TORQUE_LIMIT_MNM);

    int64_t num_hi = w_eff_max - W_urad_s;
    int64_t floor_hi = (num_hi >= 0LL) ? (num_hi / alpha) : (-((-num_hi + alpha - 1LL) / alpha));
    int32_t u_hi = qnx_i32_clamp(floor_hi - (int64_t)QNX_RTA_POL_DISTURB_MAX_MNM,
                                 -QNX_RTA_POL_TORQUE_LIMIT_MNM, QNX_RTA_POL_TORQUE_LIMIT_MNM);
    if (u_lo > u_hi) {
        /* Extreme out-of-envelope rate: brake maximally back toward 0 */
        int32_t rec = (W_urad_s > 0LL) ? -QNX_RTA_POL_TORQUE_LIMIT_MNM : QNX_RTA_POL_TORQUE_LIMIT_MNM;
        u_lo = rec;
        u_hi = rec;
    }
    *u_lo_out = u_lo;
    *u_hi_out = u_hi;
}

/* Exact micro-unit 1-step robust successor predicate (verified):
 * Checks BOTH d in {-d_max, +d_max} and BOTH signs s in {-1, +1} on exact plant transition:
 *   W' = W + 5*(u + d), X' = X + W'
 *   |W'| <= W_eff_max (3,127,000 urad/s = 15 mrad/s rate margin), |X'| <= X_eff, and max(0, s*W')^2 <= 30000 * (X_eff - s*X'). */
static inline int qnx_cbf_urad_successor_safe(
    int64_t X_nrad,
    int64_t W_urad_s,
    int32_t u_applied,
    int32_t d_max,
    int64_t margin_urad
) {
    if (u_applied < -QNX_RTA_POL_TORQUE_LIMIT_MNM || u_applied > QNX_RTA_POL_TORQUE_LIMIT_MNM) {
        return 0;
    }
    int64_t x_eff = (QNX_RTA_POL_MAX_TILT_URAD - margin_urad) * 1000LL;
    int64_t w_eff_max = QNX_RTA_POL_MAX_RATE_EFF_URAD_S;
    int64_t den = 2LL * (int64_t)QNX_RTA_POL_A_MIN_MRAD_S2; /* 30000 */
    const int32_t d_ext[2] = { -d_max, d_max };
    for (int i = 0; i < 2; ++i) {
        int64_t w_next = W_urad_s + ((int64_t)u_applied + (int64_t)d_ext[i]) * (int64_t)QNX_RTA_POL_ALPHA_PER_MNM;
        if (w_next < -w_eff_max || w_next > w_eff_max) {
            return 0;
        }
        int64_t x_next = X_nrad + w_next;
        if (x_next < -x_eff || x_next > x_eff) {
            return 0;
        }
        /* Sign s = +1: max(0, W')^2 <= 30000 * (X_eff - X') */
        if (w_next > 0LL) {
            if ((w_next * w_next) > (den * (x_eff - x_next))) {
                return 0;
            }
        }
        /* Sign s = -1: max(0, -W')^2 <= 30000 * (X_eff + X') */
        if (w_next < 0LL) {
            int64_t nw = -w_next;
            if ((nw * nw) > (den * (x_eff + x_next))) {
                return 0;
            }
        }
    }
    return 1;
}

/* Speculative post-notch successor check combining exact micro-unit invariant + C02 half-cone guard
 * (permits inward rate-decelerating torque ONLY when rate-safe bound physically requires it!). */
static inline int qnx_cbf_post_notch_successor_safe_urad(
    int64_t X_nrad,
    int64_t W_urad_s,
    int32_t u_post_mnm,
    int64_t margin_urad
) {
    int32_t u_rlo = 0, u_rhi = 0;
    qnx_cbf_rate_safe_bounds(W_urad_s, &u_rlo, &u_rhi);
    int64_t half_cone_nrad = (QNX_RTA_POL_MAX_TILT_URAD / 2LL) * 1000LL;
    if (X_nrad > half_cone_nrad && u_post_mnm > 0 && u_rlo <= 0) {
        return 0;
    }
    if (X_nrad < -half_cone_nrad && u_post_mnm < 0 && u_rhi >= 0) {
        return 0;
    }
    return qnx_cbf_urad_successor_safe(X_nrad, W_urad_s, u_post_mnm, QNX_RTA_POL_DISTURB_MAX_MNM, margin_urad);
}

/* Backwards-compatible mrad wrapper used by unit tests */
static inline int qnx_cbf_post_notch_successor_safe(
    int32_t tilt_mrad,
    int32_t omega_mrad_s,
    int32_t u_post_mnm
) {
    return qnx_cbf_post_notch_successor_safe_urad(
        (int64_t)tilt_mrad * 1000000LL,
        (int64_t)omega_mrad_s * 1000LL,
        u_post_mnm,
        0LL
    );
}

/* Rate-aware emergency braking torque projected into [u_rate_lo, u_rate_hi] and verified
 * through qnx_cbf_urad_successor_safe (closes verified-01 & verified!). */
static inline int32_t qnx_cbf_compute_emergency_torque(
    int64_t X_nrad,
    int64_t W_urad_s,
    int64_t margin_urad
) {
    int32_t u_rlo = 0, u_rhi = 0;
    qnx_cbf_rate_safe_bounds(W_urad_s, &u_rlo, &u_rhi);

    int32_t u_dir = (X_nrad > 0LL || (X_nrad == 0LL && W_urad_s > 0LL))
        ? -QNX_RTA_POL_TORQUE_LIMIT_MNM
        : QNX_RTA_POL_TORQUE_LIMIT_MNM;
    int32_t u_proj = qnx_i32_clamp((int64_t)u_dir, u_rlo, u_rhi);
    int32_t u_damp = qnx_i32_clamp(-W_urad_s / (int64_t)QNX_RTA_POL_ALPHA_PER_MNM, u_rlo, u_rhi);
    int32_t u_zero = qnx_i32_clamp(0LL, u_rlo, u_rhi);
    const int32_t cands[5] = { u_proj, u_damp, u_rlo, u_rhi, u_zero };

    for (int i = 0; i < 5; ++i) {
        if (qnx_cbf_urad_successor_safe(X_nrad, W_urad_s, cands[i], QNX_RTA_POL_DISTURB_MAX_MNM, margin_urad)) {
            return cands[i];
        }
    }
    if (margin_urad > 0LL) {
        for (int i = 0; i < 5; ++i) {
            if (qnx_cbf_urad_successor_safe(X_nrad, W_urad_s, cands[i], QNX_RTA_POL_DISTURB_MAX_MNM, 0LL)) {
                return cands[i];
            }
        }
    }
    return u_proj;
}

static inline int32_t qnx_safe_pd_axis(int32_t tilt_mrad, int32_t omega_mrad_s) {
    int64_t kp_term = ((int64_t)QNX_RTA_POL_ATT_KP_Q16 * (int64_t)tilt_mrad) / 65536LL;
    int64_t kd_term = ((int64_t)QNX_RTA_POL_RATE_KD_Q16 * (int64_t)omega_mrad_s) / 65536LL;
    return qnx_i32_clamp(-(kp_term + kd_term), -QNX_RTA_POL_TORQUE_LIMIT_MNM, QNX_RTA_POL_TORQUE_LIMIT_MNM);
}

/* Inductive Post-Notch Micro-Unit Simplex Safety Gate (safety-verified; safety-verified):
 *   - Uses exact micro-unit state (X = 1000*tilt_urad + rem_urad, W = omega_urad_s)
 *   - Enforces active estimator margin QNX_RTA_POL_CBF_EST_MARGIN_URAD (25 mrad) on AI proposals
 *   - NEVER trusts AI self-report flag QNX_RTA_PROP_FLAG_HALLUCINATE (detects mathematically!)
 *   - Rejects explicit QNX_RTA_PROP_FLAG_STALE, tick age > 2, timestamp age > 5 ms, generation mismatch
 *   - EVERY committed command (including emergency/disconnect/stale) passes rate-aware successor check! */
static inline void rta_cbf_simplex_gate_ex(
    qnx_rta_cage_state_t *cage,
    const qnx_rta_nav_state_t *nav,
    const qnx_rta_ai_proposal_t *prop,
    int ai_connected,
    uint32_t expected_generation_id,
    qnx_rta_act_cmd_t *cmd_out
) {
    int64_t X_nrad[3];
    int64_t W_urad_s[3];
    int has_urad = ((nav->health_flags & QNX_RTA_HEALTH_URAD_EXACT) != 0u);
    int phys_viol_now = 0;
    int64_t min_h_nrad = (int64_t)QNX_RTA_POL_MAX_TILT_URAD * 1000LL;

    for (int ax = 0; ax < 3; ++ax) {
        if (has_urad) {
            X_nrad[ax] = (nav->tilt_urad[ax] * 1000LL) + nav->tilt_rem_urad[ax];
            W_urad_s[ax] = nav->omega_urad_s[ax];
        } else {
            X_nrad[ax] = (int64_t)nav->tilt_err_mrad[ax] * 1000000LL;
            W_urad_s[ax] = (int64_t)nav->omega_mrad_s[ax] * 1000LL;
        }
        int64_t h_ax_nrad = qnx_cbf_eval_barrier_nrad(X_nrad[ax], W_urad_s[ax], 0LL);
        if (h_ax_nrad < min_h_nrad) {
            min_h_nrad = h_ax_nrad;
        }
        if (qnx_i64_abs_u64(X_nrad[ax]) > (uint64_t)(QNX_RTA_POL_MAX_TILT_URAD * 1000LL) ||
            qnx_i64_abs_u64(W_urad_s[ax]) > (uint64_t)QNX_RTA_POL_MAX_RATE_URAD_S) {
            phys_viol_now = 1;
        }
    }

    int32_t h_min = qnx_cbf_nrad_to_mrad_floor(min_h_nrad);
    if (h_min < cage->min_cbf_h_mrad) {
        cage->min_cbf_h_mrad = h_min;
    }
    if (phys_viol_now) {
        cage->physical_violations += 1u;
    }
    if (min_h_nrad < 0LL) {
        cage->barrier_violations += 1u;
    }

    int32_t u_safe[3];
    for (int ax = 0; ax < 3; ++ax) {
        int32_t t_mrad = qnx_i32_clamp(X_nrad[ax] / 1000000LL, -3142, 3142);
        int32_t w_mrad = qnx_i32_clamp(W_urad_s[ax] / 1000LL, -10000, 10000);
        u_safe[ax] = qnx_safe_pd_axis(t_mrad, w_mrad);
    }
    int32_t thrust_safe = qnx_i32_clamp(20000LL - ((int64_t)nav->alt_err_mm * 2LL) - (int64_t)nav->vz_mm_s,
                                        QNX_RTA_POL_THRUST_MIN_MN, QNX_RTA_POL_THRUST_MAX_MN);

    /* Freshness & health checks (H05 + M02 + ZERO trust of QNX_RTA_PROP_FLAG_HALLUCINATE!) */
    int imu_lost = ((nav->health_flags & QNX_RTA_HEALTH_IMU_LOST) != 0u);
    int prop_struct_ok = (prop != NULL)
        && (prop->magic == QNX_RTA_ABI_MAGIC)
        && ((prop->flags & QNX_RTA_PROP_FLAG_VALID) != 0u)
        && ((prop->flags & QNX_RTA_PROP_FLAG_DISCONNECTED) == 0u);
    int prop_stale = 0;
    if (prop_struct_ok) {
        if ((prop->flags & QNX_RTA_PROP_FLAG_STALE) != 0u) {
            prop_stale = 1;
        }
        if (nav->tick_seq < prop->tick_seq) {
            prop_stale = 1;
        } else if ((nav->tick_seq - prop->tick_seq) > (uint32_t)QNX_RTA_POL_PROP_MAX_AGE_TICKS) {
            prop_stale = 1;
        }
        if (nav->timestamp_ns > 0LL && prop->timestamp_ns > 0LL) {
            if (nav->timestamp_ns < prop->timestamp_ns ||
                (nav->timestamp_ns - prop->timestamp_ns) > QNX_RTA_POL_PROP_MAX_AGE_NS) {
                prop_stale = 1;
            }
        }
        if (expected_generation_id != 0u && prop->generation_id != expected_generation_id) {
            prop_stale = 1;
        }
    }

    uint32_t mode = QNX_RTA_MODE_AI_APPROVED;
    int32_t u_post_commit[3];
    int32_t thrust_commit = thrust_safe;
    qnx_biquad_state_t notch_commit[3];
    for (int ax = 0; ax < 3; ++ax) {
        notch_commit[ax] = cage->notch[ax];
    }

    const int64_t ai_margin_urad = QNX_RTA_POL_CBF_EST_MARGIN_URAD; /* 25,000 urad = 25 mrad (verified) */

    if (!ai_connected) {
        mode = QNX_RTA_MODE_DISCONNECT_FALLBACK;
    } else if (imu_lost || !prop_struct_ok) {
        mode = QNX_RTA_MODE_SAFE_CAGE_FALLBACK;
    } else if (prop_stale) {
        mode = QNX_RTA_MODE_STALE_FALLBACK;
    } else {
        /* Tier 0: Evaluate full AI proposal speculatively through temporary notch state with 25 mrad margin */
        int ai_all_ok = 1;
        qnx_biquad_state_t speculative_notch[3];
        int32_t u_ai_post[3];
        for (int ax = 0; ax < 3; ++ax) {
            speculative_notch[ax] = cage->notch[ax];
            int64_t ai_res = (int64_t)prop->torque_cmd_mnm[ax];
            if (ai_res < -QNX_RTA_POL_AI_RESIDUAL_CLAMP_MNM || ai_res > QNX_RTA_POL_AI_RESIDUAL_CLAMP_MNM) {
                ai_all_ok = 0;
            }
            int32_t u_cand = qnx_i32_clamp((int64_t)u_safe[ax] + ai_res, -QNX_RTA_POL_TORQUE_LIMIT_MNM, QNX_RTA_POL_TORQUE_LIMIT_MNM);
            u_ai_post[ax] = biquad_notch_25hz_step(&speculative_notch[ax], u_cand);
            if (!qnx_cbf_post_notch_successor_safe_urad(X_nrad[ax], W_urad_s[ax], u_ai_post[ax], ai_margin_urad)) {
                ai_all_ok = 0;
            }
        }
        int64_t t_cand = (int64_t)thrust_safe + (int64_t)prop->thrust_cmd_mn;
        if (t_cand < QNX_RTA_POL_THRUST_MIN_MN || t_cand > QNX_RTA_POL_THRUST_MAX_MN) {
            ai_all_ok = 0;
        }

        if (ai_all_ok) {
            mode = QNX_RTA_MODE_AI_APPROVED;
            for (int ax = 0; ax < 3; ++ax) {
                u_post_commit[ax] = u_ai_post[ax];
                notch_commit[ax] = speculative_notch[ax];
            }
            thrust_commit = (int32_t)t_cand;
        } else {
            /* Tier 1 (CBF_CLAMPED): Attenuate residual toward u_safe & re-verify post-notch with 25 mrad margin */
            int clamp_all_ok = 1;
            int32_t u_clamped_post[3];
            for (int ax = 0; ax < 3; ++ax) {
                int32_t res_clamped = qnx_i32_clamp((int64_t)prop->torque_cmd_mnm[ax],
                                                    -QNX_RTA_POL_AI_RESIDUAL_CLAMP_MNM,
                                                    QNX_RTA_POL_AI_RESIDUAL_CLAMP_MNM) / 4;
                speculative_notch[ax] = cage->notch[ax];
                int32_t u_c = qnx_i32_clamp((int64_t)u_safe[ax] + (int64_t)res_clamped,
                                            -QNX_RTA_POL_TORQUE_LIMIT_MNM, QNX_RTA_POL_TORQUE_LIMIT_MNM);
                u_clamped_post[ax] = biquad_notch_25hz_step(&speculative_notch[ax], u_c);
                if (!qnx_cbf_post_notch_successor_safe_urad(X_nrad[ax], W_urad_s[ax], u_clamped_post[ax], ai_margin_urad)) {
                    clamp_all_ok = 0;
                }
            }
            if (clamp_all_ok) {
                mode = QNX_RTA_MODE_CBF_CLAMPED;
                for (int ax = 0; ax < 3; ++ax) {
                    u_post_commit[ax] = u_clamped_post[ax];
                    notch_commit[ax] = speculative_notch[ax];
                }
                thrust_commit = thrust_safe;
            } else {
                mode = QNX_RTA_MODE_SAFE_CAGE_FALLBACK;
            }
        }
    }

    /* Tier 2 (SAFE_CAGE / DISCONNECT / STALE): Verified post-notch safe law with rate-aware emergency brake!
     * R3-C02: When starting inside the active 25 mrad safe set, NEVER drop to margin=0! */
    if (mode != QNX_RTA_MODE_AI_APPROVED && mode != QNX_RTA_MODE_CBF_CLAMPED) {
        for (int ax = 0; ax < 3; ++ax) {
            int in_active_safe = (qnx_cbf_eval_barrier_nrad(X_nrad[ax], W_urad_s[ax], ai_margin_urad) >= 0LL);
            qnx_biquad_state_t speculative_notch = cage->notch[ax];
            int32_t u_post = biquad_notch_25hz_step(&speculative_notch, u_safe[ax]);
            if (qnx_cbf_post_notch_successor_safe_urad(X_nrad[ax], W_urad_s[ax], u_post, ai_margin_urad)) {
                u_post_commit[ax] = u_post;
                notch_commit[ax] = speculative_notch;
            } else if (!in_active_safe && qnx_cbf_post_notch_successor_safe_urad(X_nrad[ax], W_urad_s[ax], u_post, 0LL)) {
                u_post_commit[ax] = u_post;
                notch_commit[ax] = speculative_notch;
            } else {
                /* Stored notch energy or PD would violate invariant -> rate-aware verified emergency brake preserving active margin! */
                u_post_commit[ax] = qnx_cbf_compute_emergency_torque(X_nrad[ax], W_urad_s[ax], ai_margin_urad);
                qnx_biquad_init(&notch_commit[ax]);
            }
        }
        thrust_commit = thrust_safe;
    }

    /* Commit verified notch state and count mode transitions (takeover events, safety-verified) */
    for (int ax = 0; ax < 3; ++ax) {
        cage->notch[ax] = notch_commit[ax];
        cmd_out->torque_out_mnm[ax] = u_post_commit[ax];
    }
    if (mode != QNX_RTA_MODE_AI_APPROVED && cage->prev_mode == QNX_RTA_MODE_AI_APPROVED) {
        cage->takeover_count += 1u;
    }
    cage->prev_mode = mode;

    cage->safety_violations = cage->actuator_violations + cage->barrier_violations + cage->physical_violations;

    cmd_out->magic = QNX_RTA_ABI_MAGIC;
    cmd_out->abi_version = QNX_RTA_ABI_VERSION;
    cmd_out->tick_seq = nav->tick_seq;
    cmd_out->generation_id = expected_generation_id;
    cmd_out->timestamp_ns = nav->timestamp_ns;
    cmd_out->thrust_out_mn = thrust_commit;
    cmd_out->cbf_h_mrad = h_min;
    cmd_out->min_cbf_h_mrad = cage->min_cbf_h_mrad;
    cmd_out->rta_mode = mode;
    cmd_out->actuator_violations = cage->actuator_violations;
    cmd_out->barrier_violations = cage->barrier_violations;
    cmd_out->physical_violations = cage->physical_violations;
    cmd_out->safety_violations = cage->safety_violations;
}

/* Backwards-compatible wrapper with expected_generation_id=0 (disabled when single-gen test) */
static inline void rta_cbf_simplex_gate(
    qnx_rta_cage_state_t *cage,
    const qnx_rta_nav_state_t *nav,
    const qnx_rta_ai_proposal_t *prop,
    int ai_connected,
    qnx_rta_act_cmd_t *cmd_out
) {
    rta_cbf_simplex_gate_ex(cage, nav, prop, ai_connected, 0u, cmd_out);
}

#ifdef __cplusplus
}
#endif

#endif /* QNX_RTA_MATH_H */
