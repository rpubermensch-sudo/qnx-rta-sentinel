/* SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance) */
#ifndef QNX_RTA_ABI_H
#define QNX_RTA_ABI_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Frozen Wire ABI Identifiers */
#define QNX_RTA_ABI_MAGIC            0x51525441u
#define QNX_RTA_ABI_VERSION          2u

/* Synchronous QNX MsgSend Message Types */
#define QNX_RTA_MSG_IMU_RAW          0x0101u
#define QNX_RTA_MSG_NAV_STATE        0x0102u
#define QNX_RTA_MSG_AI_PROP          0x0103u
#define QNX_RTA_MSG_ACT_CMD          0x0104u
#define QNX_RTA_MSG_CHAOS_CMD        0x0105u
#define QNX_RTA_MSG_TELEM_REQ        0x0106u

/* Deterministic 5-Mode Chaos Injection IDs */
#define QNX_RTA_CHAOS_NONE           0u
#define QNX_RTA_CHAOS_AI_HALLUCINATE 1u
#define QNX_RTA_CHAOS_AI_SIGKILL     2u
#define QNX_RTA_CHAOS_SECPOL_EACCES  3u
#define QNX_RTA_CHAOS_PRIO_STORM     4u
#define QNX_RTA_CHAOS_BYZANTINE_IMU  5u

/* 5 Genuine Simplex Safety Gate Operating Modes */
#define QNX_RTA_MODE_AI_APPROVED         0u
#define QNX_RTA_MODE_AI_ACTIVE           0u
#define QNX_RTA_MODE_CBF_CLAMPED         1u
#define QNX_RTA_MODE_SAFE_CAGE_FALLBACK  2u
#define QNX_RTA_MODE_SIMPLEX_SAFE        2u
#define QNX_RTA_MODE_DISCONNECT_FALLBACK 3u
#define QNX_RTA_MODE_STALE_FALLBACK      4u

/* Health & Proposal Flag Bits (Strictly Separate from CHAOS IDs) */
#define QNX_RTA_HEALTH_OK                (1u << 0)
#define QNX_RTA_HEALTH_IMU_DEGRADED      (1u << 1)
#define QNX_RTA_HEALTH_ESKF_RENORM       (1u << 2)
#define QNX_RTA_HEALTH_IMU_LOST          (1u << 3)
#define QNX_RTA_HEALTH_ACCEL_DEGRADED    (1u << 4)
#define QNX_RTA_HEALTH_URAD_EXACT        (1u << 5)
#define QNX_RTA_PROP_FLAG_VALID          (1u << 0)
#define QNX_RTA_PROP_FLAG_HALLUCINATE    (1u << 1)
#define QNX_RTA_PROP_FLAG_DISCONNECTED   (1u << 2)
#define QNX_RTA_PROP_FLAG_SECPOL_EACCES  (1u << 3)
#define QNX_RTA_PROP_FLAG_STALE          (1u << 4)

#define QNX_RTA_DEV_IMU_TMR          "/dev/imu_tmr"
#define QNX_RTA_DEV_NAV_ESKF         "/dev/nav_eskf"
#define QNX_RTA_DEV_RTA_GATE         "/dev/rta_gate"
#define QNX_RTA_DEV_SAFETY_CAGE      "/dev/safety_cage"
#define QNX_RTA_DEV_ACTUATOR         "/dev/actuator"
#define QNX_RTA_WATCHDOG_NAME        "rta_sup_watch"

/* Policy-Derived Exact Integer & Fixed-Point Constants (ZERO hardcoded duplicates) */
#define QNX_RTA_POL_LOOP_RATE_HZ            1000
#define QNX_RTA_POL_PERIOD_US               1000
#define QNX_RTA_POL_DEADLINE_US             1000
#define QNX_RTA_POL_DEADLINE_MISS_US        1000
#define QNX_RTA_POL_PRIO_SUPERVISOR         63
#define QNX_RTA_POL_PRIO_WATCHDOG           62
#define QNX_RTA_POL_PRIO_RTA_GATE           55
#define QNX_RTA_POL_PRIO_ACTUATOR           52
#define QNX_RTA_POL_PRIO_NAV_ESKF           50
#define QNX_RTA_POL_PRIO_IMU_TMR            48
#define QNX_RTA_POL_PRIO_AI_ADAPT           20
#define QNX_RTA_POL_PRIO_OFFLOOP_MGMT       18
#define QNX_RTA_POL_PRIO_COCKPIT_TCP        15

#define QNX_RTA_POL_IMU_REPLICAS            4
#define QNX_RTA_POL_BYZANTINE_F_MAX         1
#define QNX_RTA_POL_NIS_DOF                 3
#define QNX_RTA_POL_NIS_CHI2_THRESH_NUM     16266
#define QNX_RTA_POL_NIS_CHI2_THRESH_DEN     1000
#define QNX_RTA_POL_NIS_CHI2_THRESH_Q16     1066009
#define QNX_RTA_POL_ISOLATION_MAX_TICKS     1

#define QNX_RTA_POL_QUAT_FRAC_BITS          30
#define QNX_RTA_POL_QUAT_UNIT_Q30           1073741824
#define QNX_RTA_POL_QUAT_MIN_FLOOR_Q30      (536870912ULL)
#define QNX_RTA_POL_ESKF_ERR_DIM            15
#define QNX_RTA_POL_ESKF_Q_GYRO_Q16         655
#define QNX_RTA_POL_ESKF_R_ACCEL_Q16        6554
#define QNX_RTA_POL_QUAT_NORM_ERR_MAX_PPM   100
#define QNX_RTA_POL_FLOOR_TRUNC_BOUND_Q30   8
#define QNX_RTA_POL_PRE_INJ_DELTA_CAP_Q30   53687091
#define QNX_RTA_POL_PRE_INJ_HALF_ANGLE_MRAD 50
#define QNX_RTA_POL_PRE_INJ_NORM_SQ_MAX_Q30 1073741932
#define QNX_RTA_POL_GYRO_BIAS_CEIL_URAD_S   50000

#define QNX_RTA_POL_CBF_ALPHA_NUM           2
#define QNX_RTA_POL_CBF_ALPHA_DEN           1
#define QNX_RTA_POL_CBF_ALPHA_Q16           131072
#define QNX_RTA_POL_CBF_MARGIN_MRAD         25
#define QNX_RTA_POL_CBF_EST_MARGIN_URAD     (25000LL)
#define QNX_RTA_POL_CBF_RATE_MARGIN_URAD_S  (15000LL)
#define QNX_RTA_POL_MAX_TILT_MRAD           524
#define QNX_RTA_POL_MAX_TILT_URAD           (524000LL)
#define QNX_RTA_POL_MAX_RATE_MRAD_S         3142
#define QNX_RTA_POL_MAX_RATE_URAD_S         (3142000LL)
#define QNX_RTA_POL_MAX_RATE_EFF_URAD_S     (QNX_RTA_POL_MAX_RATE_URAD_S - QNX_RTA_POL_CBF_RATE_MARGIN_URAD_S)
#define QNX_RTA_POL_TAKEOVER_TCG_US         (25000u)
#define QNX_RTA_POL_DISTURB_MAX_MNM         500
#define QNX_RTA_POL_A_MIN_MRAD_S2           15000
#define QNX_RTA_POL_ALPHA_PER_MNM           5
#define QNX_RTA_POL_PROP_MAX_AGE_TICKS      2
#define QNX_RTA_POL_PROP_MAX_AGE_NS         (25000000LL)
#define QNX_RTA_POL_IPC_TIMEOUT_NS          (50000000ULL)
#define QNX_RTA_POL_ATT_KP_Q16              524288
#define QNX_RTA_POL_RATE_KD_Q16             98304
#define QNX_RTA_POL_TORQUE_LIMIT_MNM        10000
#define QNX_RTA_POL_THRUST_MIN_MN           0
#define QNX_RTA_POL_THRUST_MAX_MN           40000
#define QNX_RTA_POL_RTA_TAKEOVER_MAX_US     100

#define QNX_RTA_POL_NOTCH_CENTER_HZ         25
#define QNX_RTA_POL_NOTCH_B0_Q30            (1057203517LL)
#define QNX_RTA_POL_NOTCH_B1_Q30            (-2088375175LL)
#define QNX_RTA_POL_NOTCH_B2_Q30            (1057203517LL)
#define QNX_RTA_POL_NOTCH_A1_Q30            (-2088375175LL)
#define QNX_RTA_POL_NOTCH_A2_Q30            (1040665211LL)

#define QNX_RTA_POL_AI_WEIGHTS_MAX_BYTES    131072
#define QNX_RTA_POL_AI_RESIDUAL_CLAMP_MNM   4000

/* Zero-Float Frozen C11 Wire Structs (Exact 8-Byte-Aligned Sizes, Zero Duplicate Schemas) */
typedef struct qnx_rta_imu_raw {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t tick_seq;
    uint32_t fault_inject_mask;
    int64_t  timestamp_ns;
    int32_t  gyro_mrad_s[4][3];
    int32_t  accel_mm_s2[4][3];
} qnx_rta_imu_raw_t;

typedef struct qnx_rta_nav_req {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t tick_seq;
    uint32_t reserved0;
    int64_t  timestamp_ns;
    int32_t  meas_tilt_mrad[3];
    int32_t  meas_alt_err_mm;
    int32_t  meas_vz_mm_s;
    int32_t  reserved1;
} qnx_rta_nav_req_t;

typedef struct qnx_rta_nav_state {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t tick_seq;
    uint32_t generation_id;
    int64_t  timestamp_ns;
    int32_t  q_q30[4];
    int32_t  omega_mrad_s[3];
    int32_t  tilt_err_mrad[3];
    int32_t  disturb_est_mnm[3];
    int32_t  alt_err_mm;
    int32_t  vz_mm_s;
    uint32_t health_flags;
    uint32_t isolated_imu_mask;
    uint32_t isolated_accel_mask;
    uint32_t reserved0;
    /* Exact micro-unit state for remainder-preserving CBF invariance (verified) */
    int64_t  tilt_urad[3];
    int64_t  tilt_rem_urad[3];
    int64_t  omega_urad_s[3];
} qnx_rta_nav_state_t;

typedef struct qnx_rta_ai_proposal {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t generation_id;
    uint32_t tick_seq;
    int64_t  timestamp_ns;
    int32_t  torque_cmd_mnm[3];
    int32_t  thrust_cmd_mn;
    int32_t  infer_us;
    uint32_t flags;
} qnx_rta_ai_proposal_t;

typedef struct qnx_rta_act_cmd {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t tick_seq;
    uint32_t generation_id;
    int64_t  timestamp_ns;
    int32_t  torque_out_mnm[3];
    int32_t  thrust_out_mn;
    int32_t  cbf_h_mrad;
    int32_t  min_cbf_h_mrad;
    int32_t  msgsend_rtt_ns;
    uint32_t rta_mode;
    uint32_t actuator_violations;
    uint32_t barrier_violations;
    uint32_t physical_violations;
    uint32_t safety_violations;
    uint32_t dropped_ticks;
    uint32_t deadline_misses;
    uint32_t ipc_err_cnt;
    uint32_t secpol_eacces_cnt;
    uint32_t trusted_eacces_cnt;
    uint32_t ai_respawn_cnt;
    uint32_t takeover_us;
    uint32_t kill_to_disconnect_us;
} qnx_rta_act_cmd_t;

typedef struct qnx_rta_chaos_cmd {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t chaos_id;
    uint32_t duration_ticks;
    int32_t  param_i32;
    uint32_t reserved0;
} qnx_rta_chaos_cmd_t;

typedef struct qnx_rta_telem_req {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t req_kind;
    uint32_t reserved0;
} qnx_rta_telem_req_t;

/* Exact Frozen Wire Layout & Field-Offset Compile-Time Assertions (M04 / L04) */
_Static_assert(sizeof(qnx_rta_imu_raw_t) == 120u, "exact qnx_rta_imu_raw_t wire size");
_Static_assert(sizeof(qnx_rta_nav_req_t) == 48u, "exact qnx_rta_nav_req_t wire size");
_Static_assert(sizeof(qnx_rta_nav_state_t) == 176u, "exact qnx_rta_nav_state_t wire size");
_Static_assert(sizeof(qnx_rta_ai_proposal_t) == 48u, "exact qnx_rta_ai_proposal_t wire size");
_Static_assert(sizeof(qnx_rta_act_cmd_t) == 104u, "exact qnx_rta_act_cmd_t wire size");
_Static_assert(sizeof(qnx_rta_chaos_cmd_t) == 24u, "exact qnx_rta_chaos_cmd_t wire size");
_Static_assert(sizeof(qnx_rta_telem_req_t) == 16u, "exact qnx_rta_telem_req_t wire size");
_Static_assert(offsetof(qnx_rta_nav_state_t, tilt_urad) == 104u, "exact nav_state tilt_urad offset");
_Static_assert(offsetof(qnx_rta_nav_state_t, omega_urad_s) == 152u, "exact nav_state omega_urad_s offset");
_Static_assert(offsetof(qnx_rta_ai_proposal_t, torque_cmd_mnm) == 24u, "exact ai_proposal torque offset");
_Static_assert(offsetof(qnx_rta_act_cmd_t, kill_to_disconnect_us) == 100u, "exact act_cmd kill_to_disconnect offset");

#ifdef __cplusplus
}
#endif

#endif /* QNX_RTA_ABI_H */
