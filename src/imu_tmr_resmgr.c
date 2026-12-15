/* SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance) */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "qnx_rta_abi.h"
#include "qnx_rta_math.h"

#ifdef __QNX__
#include <devctl.h>
#include <sched.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/resmgr.h>
#include <sys/stat.h>
#include <unistd.h>

static qnx_rta_imu_raw_t g_latest_raw;
static qnx_imu_tmr_out_t g_latest_tmr;

static int io_write_imu(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    if (msg->i.nbytes != sizeof(qnx_rta_imu_raw_t)) {
        return EBADMSG;
    }
    if (ctp->info.srcmsglen < (ssize_t)(sizeof(msg->i) + sizeof(qnx_rta_imu_raw_t))) {
        return EBADMSG;
    }
    qnx_rta_imu_raw_t tmp;
    ssize_t nread = MsgRead(ctp->rcvid, &tmp, sizeof(tmp), sizeof(msg->i));
    if (nread != (ssize_t)sizeof(tmp)) {
        return EBADMSG;
    }
    if (tmp.magic != QNX_RTA_ABI_MAGIC || tmp.abi_version != QNX_RTA_ABI_VERSION) {
        return EBADMSG;
    }
    g_latest_raw = tmp;
    imu_tmr_vote_step(&g_latest_raw, &g_latest_tmr);
    _IO_SET_WRITE_NBYTES(ctp, msg->i.nbytes);
    return EOK;
}

static int io_read_imu(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    size_t n = (msg->i.nbytes < sizeof(g_latest_tmr)) ? msg->i.nbytes : sizeof(g_latest_tmr);
    if (MsgReply(ctp->rcvid, (long)n, &g_latest_tmr, n) == -1) {
        return errno;
    }
    return _RESMGR_NOREPLY;
}

static int io_devctl_imu(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_devctl_default(ctp, msg, ocb);
    if (status != _RESMGR_DEFAULT) {
        return status;
    }
    return ENOTTY;
}

int main(void) {
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = QNX_RTA_POL_PRIO_IMU_TMR;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == -1) {
        perror("imu_tmr: sched_setscheduler");
    }

    /* QNX kernel Priority Inheritance channel (NO _NTO_CHF_FIXED_PRIORITY) so 63f control loop
     * boosts imu_tmr_resmgr (base 48f) above {51,53,54} PRIO_STORM workers without starvation! */
    int chid = ChannelCreate(_NTO_CHF_DISCONNECT | _NTO_CHF_UNBLOCK);
    if (chid == -1) {
        perror("imu_tmr: ChannelCreate");
        return 1;
    }
    dispatch_t *dpp = dispatch_create_channel(chid, 0);
    if (dpp == NULL) {
        perror("imu_tmr: dispatch_create_channel");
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
    iofunc_attr_init(&attr, S_IFNAM | 0660, NULL, NULL);
    attr.uid = 0;
    attr.gid = 0;
    iofuncs.read = io_read_imu;
    iofuncs.write = io_write_imu;
    iofuncs.devctl = io_devctl_imu;

    int id = resmgr_attach(dpp, &rattr, QNX_RTA_DEV_IMU_TMR, _FTYPE_ANY, 0, &cfuncs, &iofuncs, &attr);
    if (id == -1) {
        perror("imu_tmr: resmgr_attach");
        return 1;
    }

    /* Drop & lock unneeded abilities for BOTH root and non-root (NO #ifdef, checked return!) */
    if (procmgr_ability(
            0,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_FORK,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_IO,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_MEM_PHYS,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_REBOOT,
            PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_CHROOT,
            PROCMGR_AID_EOL) == -1) {
        perror("imu_tmr: procmgr_ability");
        return 2;
    }

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    if (ctp == NULL) {
        perror("imu_tmr: dispatch_context_alloc");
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
    qnx_rta_imu_raw_t raw;
    qnx_imu_tmr_out_t out;
    memset(&raw, 0, sizeof(raw));
    raw.magic = QNX_RTA_ABI_MAGIC;
    raw.abi_version = QNX_RTA_ABI_VERSION;
    raw.tick_seq = 1u;
    for (int ch = 0; ch < 4; ++ch) {
        raw.gyro_mrad_s[ch][0] = 100;
        raw.gyro_mrad_s[ch][1] = -50;
        raw.gyro_mrad_s[ch][2] = 25;
        raw.accel_mm_s2[ch][2] = 9810;
    }
    raw.gyro_mrad_s[3][0] = 9000;
    raw.accel_mm_s2[2][2] = 90000;
    imu_tmr_vote_step(&raw, &out);
    printf("QNX_RTA_HOST_SIM_ONLY imu_tmr iso_g=0x%x iso_a=0x%x fused_gx=%d fused_az=%d\n",
           out.isolated_mask, out.isolated_accel_mask, out.fused_gyro_mrad_s[0], out.fused_accel_mm_s2[2]);
    return (out.isolated_mask == 0x8u && out.isolated_accel_mask == 0x4u
            && out.fused_gyro_mrad_s[0] == 100 && out.fused_accel_mm_s2[2] == 9810) ? 0 : 1;
}
#else
#error "Compile under QNX SDP 8.0 (__QNX__) or pass -DQNX_RTA_HOST_SIM=1 for host CI only."
#endif
