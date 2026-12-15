/* SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance) */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "qnx_rta_abi.h"
#include "qnx_rta_math.h"

#ifdef __QNX__
#include <fcntl.h>
#include <sched.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/resmgr.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static qnx_eskf_state_t g_eskf;
static qnx_rta_nav_state_t g_nav;
static int g_imu_fd = -1;

static int nav_open_imu_startup(int max_wait_ms) {
    int waited = 0;
    while (waited <= max_wait_ms) {
        int fd = open(QNX_RTA_DEV_IMU_TMR, O_RDONLY);
        if (fd >= 0) {
            return fd;
        }
        struct timespec ts;
        ts.tv_sec = 0;
        ts.tv_nsec = 10000000L;
        (void)nanosleep(&ts, NULL);
        waited += 10;
    }
    return -1;
}

static int io_write_nav(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    if (msg->i.nbytes != sizeof(qnx_rta_nav_req_t)) {
        return EBADMSG;
    }
    if (ctp->info.srcmsglen < (ssize_t)(sizeof(msg->i) + sizeof(qnx_rta_nav_req_t))) {
        return EBADMSG;
    }
    qnx_rta_nav_req_t req;
    ssize_t nread = MsgRead(ctp->rcvid, &req, sizeof(req), sizeof(msg->i));
    if (nread != (ssize_t)sizeof(req) || req.magic != QNX_RTA_ABI_MAGIC || req.abi_version != QNX_RTA_ABI_VERSION) {
        return EBADMSG;
    }

    qnx_imu_tmr_out_t tmr;
    memset(&tmr, 0, sizeof(tmr));
    int imu_ok = 0;
    if (g_imu_fd >= 0) {
        io_read_t rmsg;
        memset(&rmsg, 0, sizeof(rmsg));
        rmsg.i.type = _IO_READ;
        rmsg.i.combine_len = sizeof(rmsg.i);
        rmsg.i.nbytes = sizeof(tmr);
        uint64_t tout_ns = QNX_RTA_POL_IPC_TIMEOUT_NS;
        int tout_ok = (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &tout_ns, NULL) == 0);
        long rc = tout_ok ? MsgSend(g_imu_fd, &rmsg, sizeof(rmsg.i), &tmr, sizeof(tmr)) : -1L;
        if (rc == (long)sizeof(tmr)
            && tmr.magic == QNX_RTA_ABI_MAGIC
            && tmr.abi_version == QNX_RTA_ABI_VERSION
            && tmr.tick_seq == req.tick_seq) {
            imu_ok = 1;
        }
    }
    nav_eskf_step(
        &g_eskf,
        &tmr,
        req.meas_tilt_mrad,
        req.meas_alt_err_mm,
        req.meas_vz_mm_s,
        &g_nav,
        req.tick_seq,
        req.timestamp_ns
    );
    if (!imu_ok) {
        /* Propagate QNX_RTA_HEALTH_IMU_LOST fail-closed on IMU read error, timeout, or tick mismatch (HIGH-04) */
        g_nav.health_flags |= QNX_RTA_HEALTH_IMU_LOST;
    }
    _IO_SET_WRITE_NBYTES(ctp, msg->i.nbytes);
    return EOK;
}

static int io_read_nav(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    size_t n = (msg->i.nbytes < sizeof(g_nav)) ? msg->i.nbytes : sizeof(g_nav);
    if (MsgReply(ctp->rcvid, (long)n, &g_nav, n) == -1) {
        return errno;
    }
    return _RESMGR_NOREPLY;
}

int main(void) {
    qnx_eskf_init(&g_eskf);
    memset(&g_nav, 0, sizeof(g_nav));
    g_nav.magic = QNX_RTA_ABI_MAGIC;
    g_nav.abi_version = QNX_RTA_ABI_VERSION;

    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = QNX_RTA_POL_PRIO_NAV_ESKF;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == -1) {
        perror("nav_eskf: sched_setscheduler");
    }

    /* Open /dev/imu_tmr ONCE at startup and fail closed if unavailable (verified) */
    g_imu_fd = nav_open_imu_startup(2000);
    if (g_imu_fd < 0) {
        perror("nav_eskf: open /dev/imu_tmr at startup");
        return 1;
    }

    /* QNX kernel Priority Inheritance channel (NO _NTO_CHF_FIXED_PRIORITY) so 63f control loop
     * boosts nav_eskf_resmgr (base 50f) above {51,53,54} PRIO_STORM workers without starvation! */
    int chid = ChannelCreate(_NTO_CHF_DISCONNECT | _NTO_CHF_UNBLOCK);
    if (chid == -1) {
        perror("nav_eskf: ChannelCreate");
        return 1;
    }
    dispatch_t *dpp = dispatch_create_channel(chid, 0);
    if (dpp == NULL) {
        perror("nav_eskf: dispatch_create_channel");
        return 1;
    }
    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;

    resmgr_connect_funcs_t cfuncs;
    resmgr_io_funcs_t iofuncs;
    iofunc_attr_t attr;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &cfuncs, _RESMGR_IO_NFUNCS, &iofuncs);
    /* 0664 root:root -> jailed uid 1000 ai_adapt_cortex can O_RDONLY only (writes EACCES) */
    iofunc_attr_init(&attr, S_IFNAM | 0664, NULL, NULL);
    attr.uid = 0;
    attr.gid = 0;
    iofuncs.read = io_read_nav;
    iofuncs.write = io_write_nav;

    if (resmgr_attach(dpp, &rattr, QNX_RTA_DEV_NAV_ESKF, _FTYPE_ANY, 0, &cfuncs, &iofuncs, &attr) == -1) {
        perror("nav_eskf: resmgr_attach");
        return 1;
    }

    if (procmgr_ability(
            0,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_FORK,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_IO,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_MEM_PHYS,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_REBOOT,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_CHROOT,
            PROCMGR_AID_EOL) == -1) {
        perror("nav_eskf: procmgr_ability");
        return 2;
    }

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    if (ctp == NULL) {
        perror("nav_eskf: dispatch_context_alloc");
        return 1;
    }
    while (1) {
        ctp = dispatch_block(ctp);
        if (ctp == NULL) {
            break;
        }
        dispatch_handler(ctp);
    }
    return 0;
}

#elif defined(QNX_RTA_HOST_SIM)
/* QNX_RTA_HOST_SIM_ONLY: Host CI unit-test entrypoint (NEVER claims QNX 8.0 target!) */
int main(void) {
    qnx_eskf_state_t st;
    qnx_eskf_init(&st);
    qnx_imu_tmr_out_t tmr;
    memset(&tmr, 0, sizeof(tmr));
    tmr.fused_gyro_mrad_s[0] = 500;
    tmr.fused_accel_mm_s2[2] = 9810;
    tmr.healthy_count = 4u;
    tmr.healthy_accel_count = 4u;
    int32_t tilt[3] = {10, -5, 0};
    qnx_rta_nav_state_t nav;
    for (uint32_t k = 0; k < 200u; ++k) {
        nav_eskf_step(&st, &tmr, tilt, 0, 0, &nav, k, (int64_t)k * 1000000LL);
    }
    uint64_t n2 = 0ULL;
    for (int i = 0; i < 4; ++i) {
        uint64_t a = qnx_i64_abs_u64((int64_t)nav.q_q30[i]);
        n2 += a * a;
    }
    uint64_t norm = qnx_isqrt64(n2);
    int64_t err_q30 = (int64_t)norm - (int64_t)QNX_RTA_POL_QUAT_UNIT_Q30;
    if (err_q30 < 0) err_q30 = -err_q30;
    printf("QNX_RTA_HOST_SIM_ONLY nav_eskf norm_err_q30=%lld bias_x=%d\n",
           (long long)err_q30, st.gyro_bias_urad_s[0]);
    return (err_q30 <= QNX_RTA_POL_FLOOR_TRUNC_BOUND_Q30 && st.gyro_bias_urad_s[0] > 0) ? 0 : 1;
}
#else
#error "Compile under QNX SDP 8.0 (__QNX__) or pass -DQNX_RTA_HOST_SIM=1 for host CI only."
#endif
