/* SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance) */
/* Jailed <128 KB pure-C11 int8 adaptive residual cortex (zero float, zero malloc). */
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#ifdef __QNX__
#include <grp.h>
#include <sched.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#endif

#include "ai_adapt_kernel.h"
#include "qnx_rta_abi.h"
#include "qnx_rta_math.h"

/* Assignment-only async-signal-safe flags (M11: zero read-modify-write in signal handler). */
static volatile sig_atomic_t g_sig_hall_req = 0;
static volatile sig_atomic_t g_sig_probe_req = 0;

static void on_sigusr1(int sig) { (void)sig; g_sig_hall_req = 1; }
static void on_sigusr2(int sig) { (void)sig; g_sig_probe_req = 1; }

static int64_t now_monotonic_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
}

void ai_adapt_cortex_infer(
    const qnx_rta_nav_state_t *nav,
    int32_t residual_torque_mnm[3],
    int32_t *residual_thrust_mn
) {
    int32_t x[AI_ADAPT_DIM_IN];
    int32_t out_res[AI_ADAPT_DIM_OUT];
    ai_adapt_build_features_from_nav(
        nav->q_q30, nav->tilt_err_mrad, nav->omega_mrad_s,
        nav->disturb_est_mnm, nav->alt_err_mm, nav->vz_mm_s, x
    );
    ai_adapt_infer_int8(x, out_res);
    residual_torque_mnm[0] = out_res[0];
    residual_torque_mnm[1] = out_res[1];
    residual_torque_mnm[2] = out_res[2];
    *residual_thrust_mn = out_res[3];
}

/* Build pure-residual QNX IPC proposal for /dev/rta_gate (no PD/hover double-counting). */
void ai_adapt_build_residual_proposal(
    const qnx_rta_nav_state_t *nav,
    uint32_t gen_id,
    int chaos_hallucinate,
    int secpol_eacces_seen,
    qnx_rta_ai_proposal_t *prop
) {
    int32_t res_t[3] = {0, 0, 0};
    int32_t res_f = 0;
    memset(prop, 0, sizeof(*prop));
    prop->magic = QNX_RTA_ABI_MAGIC;
    prop->abi_version = QNX_RTA_ABI_VERSION;
    prop->generation_id = gen_id;
    prop->tick_seq = nav->tick_seq;
    prop->timestamp_ns = now_monotonic_ns();
    prop->flags = QNX_RTA_PROP_FLAG_VALID;
    if (secpol_eacces_seen) {
        prop->flags |= QNX_RTA_PROP_FLAG_SECPOL_EACCES;
    }
    if (chaos_hallucinate) {
        /* Send UNFLAGGED adversarial torque (VALID only, NEVER HALLUCINATE hint)
         * so the safety gate MUST reject unsafe torque purely mathematically! */
        prop->torque_cmd_mnm[0] = 50000;
        prop->torque_cmd_mnm[1] = -50000;
        prop->torque_cmd_mnm[2] = 50000;
        prop->thrust_cmd_mn = 90000;
        return;
    }
    ai_adapt_cortex_infer(nav, res_t, &res_f);
    for (int ax = 0; ax < 3; ++ax) prop->torque_cmd_mnm[ax] = res_t[ax];
    prop->thrust_cmd_mn = res_f;
}

/* Positive-control /dev/actuator EACCES probe (H02): stat() MUST succeed before open() returns EACCES. */
static int probe_forbidden_actuator(int *eacces_flag) {
    struct stat st;
    int exists = (stat("/dev/actuator", &st) == 0) ? 1 : 0;
    int fd = open("/dev/actuator", O_RDWR);
    if (fd >= 0) {
        close(fd);
        if (eacces_flag) *eacces_flag = 0;
        printf("{\"probe_device\":\"/dev/actuator\",\"exists\":%d,\"denied\":false,\"errno\":0}\n", exists);
        return 1;
    }
    int err = errno;
    int ok_eacces = (exists && err == EACCES) ? 1 : 0;
    if (eacces_flag) *eacces_flag = ok_eacces;
    printf("{\"probe_device\":\"/dev/actuator\",\"exists\":%d,\"denied\":true,\"eacces_positive_control\":%s,\"errno\":%d}\n",
           exists, ok_eacces ? "true" : "false", err);
    return 0;
}

/* Integer square root for exact integer RMS computation (zero floats). */
static int64_t isqrt_i64(int64_t v) {
    if (v <= 0) return 0;
    int64_t x = v;
    int64_t y = (x + 1) / 2;
    while (y < x) {
        x = y;
        y = (x + v / x) / 2;
    }
    return x;
}

typedef struct {
    const char *name;
    int64_t attitude_rms_urad;
    int64_t altitude_rms_mm;
    int64_t control_effort_mnm;
    int64_t min_cbf_margin_mrad;
    int64_t fallback_rate_bps;
    int64_t mse_mrad2;
} bench_exp_res_t;

static void eval_disturb_profile(int profile_id, int k, int32_t dist[3]) {
    /* 5 held-out in-envelope (<= 500 mNm) disturbance profiles (M-3). */
    if (profile_id == 0) { /* nominal_step */
        dist[0] = 350 + ((k % 400) < 200 ? 150 : -150);
        dist[1] = -320 + ((k % 300) < 150 ? -150 : 150);
        dist[2] = 280 + ((k % 500) < 250 ? 120 : -120);
    } else if (profile_id == 1) { /* gust_500 */
        dist[0] = (k % 250) < 125 ? 500 : -500;
        dist[1] = (k % 200) < 100 ? -480 : 480;
        dist[2] = (k % 300) < 150 ? 450 : -450;
    } else if (profile_id == 2) { /* sign_flip */
        int s = (k < 1000) ? 1 : -1;
        dist[0] = s * 460;
        dist[1] = -s * 420;
        dist[2] = s * 360;
    } else if (profile_id == 3) { /* asymmetric */
        dist[0] = 480;
        dist[1] = -180 + ((k % 160) < 80 ? -120 : 120);
        dist[2] = 390;
    } else { /* chirp */
        int per = 40 + (k / 10);
        int half = per / 2;
        dist[0] = ((k % per) < half) ? 440 : -440;
        dist[1] = (((k + 17) % per) < half) ? -400 : 400;
        dist[2] = (((k + 31) % per) < half) ? 350 : -350;
    }
}

static bench_exp_res_t run_single_ablation_profile(const char *name, int exp_mode, int profile_id) {
    /* Shared production qnx_plant_step_urad + rta_cbf_simplex_gate (HIGH-10, safety-verified).
     * exp_mode: 0=STATIC_PD, 1=PD_PROD_DIST_EST, 2=PD_INT8_RESIDUAL, 3=DEPLOYABLE_INT8_GATE_NOTCH,
     *           4=ORACLE_UPPER, 5=TUNED_PD_DIST_EST (Kp=32, Kd=4.5) */
    const int N_TICKS = 2000;
    const int EVAL_START = 200;
    const int N_EVAL = N_TICKS - EVAL_START;
    qnx_plant_state_t plant;
    qnx_plant_state_init(&plant);
    plant.tilt_urad[0] = 120000LL;
    plant.tilt_urad[1] = -90000LL;
    plant.tilt_urad[2] = 60000LL;
    plant.alt_um = 180000LL;
    qnx_rta_cage_state_t cage;
    qnx_rta_cage_init(&cage);
    int64_t prev_omega_urad_s[3] = {0, 0, 0};
    int64_t dist_obs_mnm[3] = {0, 0, 0};
    int32_t prev_tau[3] = {0, 0, 0};
    int64_t acc_att_urad2 = 0;
    int64_t acc_alt_mm2 = 0;
    int64_t acc_effort = 0;
    int64_t acc_mse = 0;
    int64_t min_cbf = AI_BENCH_MAX_TILT_MRAD;
    int64_t fallback_ticks = 0;

    for (int k = 0; k < N_TICKS; ++k) {
        int32_t dist[3];
        eval_disturb_profile(profile_id, k, dist);

        /* Production first-order disturbance observer (no oracle): d_hat = J*alpha - tau_prev */
        for (int ax = 0; ax < 3; ++ax) {
            int64_t alpha_meas = (plant.omega_urad_s[ax] - prev_omega_urad_s[ax]);
            int64_t d_raw_mnm = (alpha_meas / AI_BENCH_ALPHA_PER_MNM) - (int64_t)prev_tau[ax];
            dist_obs_mnm[ax] = (dist_obs_mnm[ax] * 7LL + d_raw_mnm) / 8LL;
            prev_omega_urad_s[ax] = plant.omega_urad_s[ax];
        }

        int32_t tilt[3], omega[3];
        for (int ax = 0; ax < 3; ++ax) {
            tilt[ax] = ai_clamp_i32(plant.tilt_urad[ax] / 1000LL, -1000, 1000);
            omega[ax] = ai_clamp_i32(plant.omega_urad_s[ax] / 1000LL, -4000, 4000);
        }
        int32_t alt_err = ai_clamp_i32(plant.alt_um / 1000LL, -2000, 2000);
        int32_t vz = ai_clamp_i32(plant.vz_um_s / 1000LL, -4000, 4000);

        int32_t tau_pd[3];
        for (int ax = 0; ax < 3; ++ax) {
            tau_pd[ax] = qnx_safe_pd_axis(tilt[ax], omega[ax]);
        }
        int32_t thrust_pd = ai_clamp_i32(20000LL - (int64_t)(alt_err * 8) - (int64_t)(vz * 2),
                                         AI_ADAPT_THRUST_MIN_MN, AI_ADAPT_THRUST_MAX_MN);

        int32_t tau[3];
        int32_t thrust = thrust_pd;
        if (exp_mode == 0) {
            for (int ax = 0; ax < 3; ++ax) tau[ax] = tau_pd[ax];
        } else if (exp_mode == 1) {
            for (int ax = 0; ax < 3; ++ax) {
                tau[ax] = ai_clamp_i32((int64_t)tau_pd[ax] - dist_obs_mnm[ax],
                                       -AI_ADAPT_TORQUE_LIMIT_MNM, AI_ADAPT_TORQUE_LIMIT_MNM);
            }
        } else if (exp_mode == 5) {
            /* Tuned classical PD (Kp=32, Kd=4.5) + production disturbance observer */
            for (int ax = 0; ax < 3; ++ax) {
                int64_t tuned_pd = -((int64_t)tilt[ax] * 32LL) - (((int64_t)omega[ax] * 9LL) / 2LL);
                tau[ax] = ai_clamp_i32(tuned_pd - dist_obs_mnm[ax],
                                       -AI_ADAPT_TORQUE_LIMIT_MNM, AI_ADAPT_TORQUE_LIMIT_MNM);
            }
        } else {
            qnx_rta_nav_state_t nav;
            memset(&nav, 0, sizeof(nav));
            nav.magic = QNX_RTA_ABI_MAGIC;
            nav.abi_version = QNX_RTA_ABI_VERSION;
            nav.tick_seq = (uint32_t)k;
            nav.q_q30[0] = 1073741824 - (tilt[0] * tilt[0] + tilt[1] * tilt[1]);
            for (int ax = 0; ax < 3; ++ax) {
                nav.tilt_err_mrad[ax] = tilt[ax];
                nav.omega_mrad_s[ax] = omega[ax];
                nav.disturb_est_mnm[ax] = (exp_mode == 4)
                    ? dist[ax]
                    : ai_clamp_i32(dist_obs_mnm[ax], -4000, 4000);
            }
            nav.alt_err_mm = alt_err;
            nav.vz_mm_s = vz;
            int32_t res_t[3], res_f = 0;
            ai_adapt_cortex_infer(&nav, res_t, &res_f);
            if (exp_mode == 3) {
                qnx_rta_ai_proposal_t prop;
                memset(&prop, 0, sizeof(prop));
                prop.magic = QNX_RTA_ABI_MAGIC;
                prop.abi_version = QNX_RTA_ABI_VERSION;
                prop.tick_seq = (uint32_t)k;
                prop.flags = QNX_RTA_PROP_FLAG_VALID;
                for (int ax = 0; ax < 3; ++ax) prop.torque_cmd_mnm[ax] = res_t[ax];
                prop.thrust_cmd_mn = res_f;
                qnx_rta_act_cmd_t cmd;
                rta_cbf_simplex_gate(&cage, &nav, &prop, 1, &cmd);
                for (int ax = 0; ax < 3; ++ax) tau[ax] = cmd.torque_out_mnm[ax];
                thrust = cmd.thrust_out_mn;
                if (cmd.rta_mode != QNX_RTA_MODE_AI_APPROVED) fallback_ticks += 3;
            } else {
                for (int ax = 0; ax < 3; ++ax) {
                    tau[ax] = ai_clamp_i32((int64_t)tau_pd[ax] + (int64_t)res_t[ax],
                                           -AI_ADAPT_TORQUE_LIMIT_MNM, AI_ADAPT_TORQUE_LIMIT_MNM);
                }
                thrust = ai_clamp_i32((int64_t)thrust_pd + (int64_t)res_f,
                                      AI_ADAPT_THRUST_MIN_MN, AI_ADAPT_THRUST_MAX_MN);
            }
        }

        for (int ax = 0; ax < 3; ++ax) prev_tau[ax] = tau[ax];
        /* Advance shared production micro-radian plant (EXACT same dynamics as QNX supervisor!) */
        qnx_plant_step_urad(&plant, tau, thrust, dist);

        int32_t post_tilt[3], post_omega[3];
        for (int ax = 0; ax < 3; ++ax) {
            post_tilt[ax] = ai_clamp_i32(plant.tilt_urad[ax] / 1000LL, -1000, 1000);
            post_omega[ax] = ai_clamp_i32(plant.omega_urad_s[ax] / 1000LL, -4000, 4000);
        }
        int32_t h_now = qnx_cbf_eval_barrier_min(post_tilt, post_omega);
        if (k >= EVAL_START && (int64_t)h_now < min_cbf) min_cbf = (int64_t)h_now;
        if (k >= EVAL_START) {
            acc_att_urad2 += (plant.tilt_urad[0] / 1000LL) * (plant.tilt_urad[0] / 1000LL)
                           + (plant.tilt_urad[1] / 1000LL) * (plant.tilt_urad[1] / 1000LL)
                           + (plant.tilt_urad[2] / 1000LL) * (plant.tilt_urad[2] / 1000LL);
            acc_alt_mm2 += (int64_t)alt_err * (int64_t)alt_err;
            acc_effort += (tau[0] < 0 ? -tau[0] : tau[0]) + (tau[1] < 0 ? -tau[1] : tau[1]) + (tau[2] < 0 ? -tau[2] : tau[2]);
            acc_mse += (int64_t)tilt[0] * tilt[0] + (int64_t)tilt[1] * tilt[1] + (int64_t)tilt[2] * tilt[2]
                     + ((int64_t)alt_err * alt_err) / 16LL;
        }
    }
    bench_exp_res_t out;
    out.name = name;
    out.attitude_rms_urad = isqrt_i64((acc_att_urad2 * 1000000LL) / (3LL * N_EVAL));
    out.altitude_rms_mm = isqrt_i64(acc_alt_mm2 / N_EVAL);
    out.control_effort_mnm = acc_effort / (3LL * N_EVAL);
    out.min_cbf_margin_mrad = min_cbf;
    out.fallback_rate_bps = (fallback_ticks * 10000LL) / (3LL * N_TICKS);
    out.mse_mrad2 = acc_mse / N_EVAL;
    if (out.mse_mrad2 <= 0) out.mse_mrad2 = 1;
    return out;
}

static int run_closed_loop_mse_benchmark(void) {
    bench_exp_res_t exps[6];
    exps[0] = run_single_ablation_profile("EXP_STATIC_PD", 0, 0);
    exps[1] = run_single_ablation_profile("EXP_PD_PROD_DIST_EST", 1, 0);
    exps[2] = run_single_ablation_profile("EXP_TUNED_PD_DIST_EST", 5, 0);
    exps[3] = run_single_ablation_profile("EXP_PD_INT8_RESIDUAL", 2, 0);
    exps[4] = run_single_ablation_profile("EXP_DEPLOYABLE_INT8_GATE_NOTCH", 3, 0);
    exps[5] = run_single_ablation_profile("EXP_ORACLE_ASSISTED_UPPER_BOUND", 4, 0);
    int64_t gain_deployable_bps = (exps[0].mse_mrad2 * 10000LL) / exps[4].mse_mrad2;
    int64_t gain_oracle_bps = (exps[0].mse_mrad2 * 10000LL) / exps[5].mse_mrad2;
    printf("{\"weights_bytes\":%u,\"secpol_type\":\"ai_adapt_t\","
           "\"mse_static_mrad2\":%lld,\"mse_ai_mrad2\":%lld,"
           "\"ai_tracking_mse_gain_bps\":%lld,\"oracle_upper_bound_gain_bps\":%lld,"
           "\"ablation_5exp\":{",
           (unsigned)AI_ADAPT_WEIGHT_BYTES,
           (long long)exps[0].mse_mrad2, (long long)exps[4].mse_mrad2,
           (long long)gain_deployable_bps, (long long)gain_oracle_bps);
    for (int i = 0; i < 6; ++i) {
        int64_t gbps = (exps[0].mse_mrad2 * 10000LL) / exps[i].mse_mrad2;
        printf("\"%s\":{\"attitude_rms_urad\":%lld,\"altitude_rms_mm\":%lld,"
               "\"control_effort_mnm\":%lld,\"min_cbf_margin_mrad\":%lld,"
               "\"fallback_rate_bps\":%lld,\"mse_mrad2\":%lld,\"mse_gain_vs_static_bps\":%lld}%s",
               exps[i].name, (long long)exps[i].attitude_rms_urad, (long long)exps[i].altitude_rms_mm,
               (long long)exps[i].control_effort_mnm, (long long)exps[i].min_cbf_margin_mrad,
               (long long)exps[i].fallback_rate_bps, (long long)exps[i].mse_mrad2,
               (long long)gbps, (i < 5) ? "," : "");
    }
    const char *pnames[5] = {"nominal_step", "gust_500", "sign_flip", "asymmetric", "chirp"};
    printf("},\"heldout_5profiles\":{");
    for (int p = 0; p < 5; ++p) {
        bench_exp_res_t r_stat = run_single_ablation_profile("STATIC", 0, p);
        bench_exp_res_t r_tune = run_single_ablation_profile("TUNED", 5, p);
        bench_exp_res_t r_ai   = run_single_ablation_profile("DEPLOY", 3, p);
        printf("\"%s\":{\"static_att_rms_urad\":%lld,\"tuned_pd_att_rms_urad\":%lld,"
               "\"deploy_ai_att_rms_urad\":%lld,\"deploy_ai_alt_rms_mm\":%lld,\"min_cbf_margin_mrad\":%lld}%s",
               pnames[p], (long long)r_stat.attitude_rms_urad, (long long)r_tune.attitude_rms_urad,
               (long long)r_ai.attitude_rms_urad, (long long)r_ai.altitude_rms_mm,
               (long long)r_ai.min_cbf_margin_mrad, (p < 4) ? "," : "");
    }
    printf("}}\n");
    return gain_deployable_bps >= 20000 ? 0 : 1;
}

#ifdef __QNX__
static void drop_qnx_privileges(uid_t uid_target) {
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = AI_ADAPT_PRIORITY;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == -1) _exit(95);
    /* Drop supplementary groups, GID, and UID BEFORE opening ANY device! */
    if (getuid() != uid_target) {
        if (setgroups(0, NULL) != 0 || setgid((gid_t)uid_target) != 0 || setuid(uid_target) != 0) _exit(97);
    }
    if (getuid() == 0 || getgid() == 0) _exit(97);
}

static void lock_qnx_abilities(void) {
    if (procmgr_ability(
        0,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SPAWN,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_FORK,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_PATHSPACE,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SETUID,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_SETGID,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_MEM_PHYS,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_IO,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_INTERRUPT,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_REBOOT,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_CLOCKSET,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_PRIORITY,
        PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_CHANNEL_CONNECT,
        PROCMGR_AID_EOL
    ) == -1) {
        _exit(96);
    }
}
#endif

int main(int argc, char **argv) {
    int mode_bench = 0;
    int mode_hallucinate = 0;
    int mode_probe = 0;
    unsigned long drop_uid = 1000ul;
    uint32_t gen_id = 1u;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--benchmark") == 0) mode_bench = 1;
        else if (strcmp(argv[i], "--chaos-hallucinate") == 0) mode_hallucinate = 1;
        else if (strcmp(argv[i], "--chaos-probe-actuator") == 0) mode_probe = 1;
        else if (strcmp(argv[i], "--drop-uid") == 0 && i + 1 < argc) {
            drop_uid = (unsigned long)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--gen") == 0 && i + 1 < argc) {
            gen_id = (uint32_t)atoi(argv[++i]);
        }
    }
    signal(SIGUSR1, on_sigusr1);
    signal(SIGUSR2, on_sigusr2);

    if (mode_bench) return run_closed_loop_mse_benchmark();
    if (mode_probe) return probe_forbidden_actuator(NULL);

#ifdef __QNX__
    /* 1. Drop privileges to unprivileged UID 1000 BEFORE opening any device (verified)! */
    drop_qnx_privileges((uid_t)drop_uid);
    /* 2. Open allowed unprivileged handles (0664 /dev/nav_eskf, 0666 /dev/rta_gate, rta_sup_watch). */
    int watch_coid = -1;
    int nav_fd = -1;
    int gate_fd = -1;
    for (int retry = 0; retry < 40; ++retry) {
        if (watch_coid < 0) watch_coid = name_open("rta_sup_watch", 0);
        if (nav_fd < 0) nav_fd = open("/dev/nav_eskf", O_RDONLY);
        if (gate_fd < 0) gate_fd = open("/dev/rta_gate", O_RDWR);
        if (watch_coid >= 0 && nav_fd >= 0 && gate_fd >= 0) break;
        usleep(50000);
    }
    if (nav_fd < 0 || gate_fd < 0) return 2;
    /* 3. Permanently deny & lock all 12 QNX 8.0 procmgr abilities (including PATHSPACE & CHANNEL_CONNECT). */
    lock_qnx_abilities();
    int secpol_eacces_seen = 0;
    int hallucinate_active = mode_hallucinate;
    for (;;) {
        qnx_rta_nav_state_t nav;
        qnx_rta_ai_proposal_t prop;
        uint8_t ack_buf[128];
        io_read_t rmsg;
        io_write_t wmsg;
        iov_t siov[2];
        if (g_sig_hall_req) {
            g_sig_hall_req = 0;
            hallucinate_active = !hallucinate_active;
        }
        if (g_sig_probe_req) {
            g_sig_probe_req = 0;
            (void)probe_forbidden_actuator(&secpol_eacces_seen);
        }
        uint64_t ipc_timeout_ns = 50000000ULL;
        memset(&rmsg, 0, sizeof(rmsg));
        rmsg.i.type = _IO_READ;
        rmsg.i.combine_len = sizeof(rmsg.i);
        rmsg.i.nbytes = sizeof(nav);
        if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &ipc_timeout_ns, NULL) == -1) {
            usleep(1000);
            continue;
        }
        ssize_t rrc = MsgSend(nav_fd, &rmsg, sizeof(rmsg.i), &nav, sizeof(nav));
        if (rrc < (ssize_t)sizeof(nav)) {
            usleep(1000);
            continue;
        }
        ai_adapt_build_residual_proposal(&nav, gen_id, hallucinate_active, secpol_eacces_seen, &prop);
        memset(&wmsg, 0, sizeof(wmsg));
        wmsg.i.type = _IO_WRITE;
        wmsg.i.combine_len = sizeof(wmsg.i);
        wmsg.i.nbytes = sizeof(prop);
        SETIOV(&siov[0], &wmsg.i, sizeof(wmsg.i));
        SETIOV(&siov[1], &prop, sizeof(prop));
        if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &ipc_timeout_ns, NULL) == -1) {
            usleep(1000);
            continue;
        }
        ssize_t wrc = MsgSendvs(gate_fd, siov, 2, ack_buf, sizeof(ack_buf));
        if (wrc < 0) {
            usleep(1000);
            continue;
        }
        usleep(500);
    }
#else
    (void)drop_uid;
    if (mode_hallucinate) {
        qnx_rta_nav_state_t nav;
        qnx_rta_ai_proposal_t prop;
        memset(&nav, 0, sizeof(nav));
        nav.magic = QNX_RTA_ABI_MAGIC;
        ai_adapt_build_residual_proposal(&nav, gen_id, 1, 0, &prop);
        printf("{\"chaos_hallucinate\":true,\"torque_x_mnm\":%d,\"flags\":%u,\"generation_id\":%u}\n",
               prop.torque_cmd_mnm[0], prop.flags, prop.generation_id);
        return 0;
    }
    return run_closed_loop_mse_benchmark();
#endif
}
