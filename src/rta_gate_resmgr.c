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
#include <unistd.h>

static qnx_rta_cage_state_t g_cage;
static qnx_rta_ai_proposal_t g_latest_prop;
static qnx_rta_act_cmd_t g_latest_cmd;
static iofunc_attr_t g_attr_gate;
static iofunc_attr_t g_attr_cage;
static int g_ai_connected = 0;
static int g_ai_scoid = -1;
static uint32_t g_secpol_eacces_cnt = 0u;
static uint32_t g_last_eacces_tick = 0xFFFFFFFFu;

/* Separate endpoint dispatch (verified):
 *   /dev/rta_gate    (0666): accepts ONLY qnx_rta_ai_proposal_t from jailed AI
 *   /dev/safety_cage (0660 root:root): accepts ONLY qnx_rta_nav_state_t from uid==0 supervisor */
static int io_write_rta_gate(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    iofunc_ocb_t *iocb = (iofunc_ocb_t *)ocb;
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    if (iocb->attr == &g_attr_gate) {
        if (msg->i.nbytes != sizeof(qnx_rta_ai_proposal_t)) {
            return EACCES;
        }
        if (ctp->info.srcmsglen < (ssize_t)(sizeof(msg->i) + sizeof(qnx_rta_ai_proposal_t))) {
            return EBADMSG;
        }
        qnx_rta_ai_proposal_t prop;
        ssize_t nread = MsgRead(ctp->rcvid, &prop, sizeof(prop), sizeof(msg->i));
        if (nread != (ssize_t)sizeof(prop) || prop.magic != QNX_RTA_ABI_MAGIC || prop.abi_version != QNX_RTA_ABI_VERSION) {
            return EBADMSG;
        }
        g_latest_prop = prop;
        g_ai_connected = 1;
        g_ai_scoid = ctp->info.scoid;
        if ((prop.flags & QNX_RTA_PROP_FLAG_SECPOL_EACCES) != 0u && prop.tick_seq != g_last_eacces_tick) {
            g_secpol_eacces_cnt += 1u;
            g_last_eacces_tick = prop.tick_seq;
        }
        g_latest_cmd.secpol_eacces_cnt = g_secpol_eacces_cnt;
        if (MsgReply(ctp->rcvid, (long)sizeof(g_latest_cmd), &g_latest_cmd, sizeof(g_latest_cmd)) == -1) {
            return errno;
        }
        return _RESMGR_NOREPLY;
    }

    if (iocb->attr == &g_attr_cage) {
        struct _client_info *cinfo = NULL;
        if (ConnectClientInfoExt(ctp->info.scoid, &cinfo, 0) == -1 || cinfo == NULL || cinfo->cred.euid != 0u) {
            if (cinfo != NULL) {
                (void)ClientInfoExtFree(&cinfo);
            }
            return EACCES;
        }
        (void)ClientInfoExtFree(&cinfo);
        if (msg->i.nbytes != sizeof(qnx_rta_nav_state_t)) {
            return EBADMSG;
        }
        if (ctp->info.srcmsglen < (ssize_t)(sizeof(msg->i) + sizeof(qnx_rta_nav_state_t))) {
            return EBADMSG;
        }
        qnx_rta_nav_state_t nav;
        ssize_t nread = MsgRead(ctp->rcvid, &nav, sizeof(nav), sizeof(msg->i));
        if (nread != (ssize_t)sizeof(nav) || nav.magic != QNX_RTA_ABI_MAGIC || nav.abi_version != QNX_RTA_ABI_VERSION) {
            return EBADMSG;
        }
        rta_cbf_simplex_gate_ex(&g_cage, &nav, &g_latest_prop, g_ai_connected, nav.generation_id, &g_latest_cmd);
        g_latest_cmd.secpol_eacces_cnt = g_secpol_eacces_cnt;
        if (MsgReply(ctp->rcvid, (long)sizeof(g_latest_cmd), &g_latest_cmd, sizeof(g_latest_cmd)) == -1) {
            return errno;
        }
        return _RESMGR_NOREPLY;
    }
    return EACCES;
}

static int io_read_safety_cage(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    size_t n = (msg->i.nbytes < sizeof(g_latest_cmd)) ? msg->i.nbytes : sizeof(g_latest_cmd);
    if (MsgReply(ctp->rcvid, (long)n, &g_latest_cmd, n) == -1) {
        return errno;
    }
    return _RESMGR_NOREPLY;
}

/* Native QNX 8.0 close_ocb hook invoked via _PULSE_CODE_DISCONNECT without leaking scoids */
static int io_close_rta_gate(resmgr_context_t *ctp, void *reserved, RESMGR_OCB_T *ocb) {
    iofunc_ocb_t *iocb = (iofunc_ocb_t *)ocb;
    if (ctp != NULL && iocb->attr == &g_attr_gate && ctp->info.scoid == g_ai_scoid) {
        g_ai_connected = 0;
        g_ai_scoid = -1;
        g_latest_prop.flags |= QNX_RTA_PROP_FLAG_DISCONNECTED;
        g_latest_cmd.rta_mode = QNX_RTA_MODE_DISCONNECT_FALLBACK;
    }
    return iofunc_close_ocb_default(ctp, reserved, ocb);
}

int main(void) {
    qnx_rta_cage_init(&g_cage);
    memset(&g_latest_prop, 0, sizeof(g_latest_prop));
    memset(&g_latest_cmd, 0, sizeof(g_latest_cmd));
    g_latest_cmd.magic = QNX_RTA_ABI_MAGIC;
    g_latest_cmd.abi_version = QNX_RTA_ABI_VERSION;

    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = QNX_RTA_POL_PRIO_RTA_GATE;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == -1) {
        perror("rta_gate: sched_setscheduler");
    }

    /* Fixed-priority QNX channel preserving _NTO_CHF_UNBLOCK & _NTO_CHF_DISCONNECT so ai_adapt_cortex never demotes rta_gate_resmgr (H-B: exact 55f!) */
    int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY | _NTO_CHF_DISCONNECT | _NTO_CHF_UNBLOCK);
    if (chid == -1) {
        perror("rta_gate: ChannelCreate");
        return 1;
    }
    dispatch_t *dpp = dispatch_create_channel(chid, 0);
    if (dpp == NULL) {
        perror("rta_gate: dispatch_create_channel");
        return 1;
    }

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;

    resmgr_connect_funcs_t cfuncs;
    resmgr_io_funcs_t iofuncs;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &cfuncs, _RESMGR_IO_NFUNCS, &iofuncs);
    /* /dev/rta_gate: 0666 proposals-only; /dev/safety_cage: 0660 root:root nav_state-only */
    iofunc_attr_init(&g_attr_gate, S_IFNAM | 0666, NULL, NULL);
    iofunc_attr_init(&g_attr_cage, S_IFNAM | 0660, NULL, NULL);
    g_attr_cage.uid = 0;
    g_attr_cage.gid = 0;
    iofuncs.write = io_write_rta_gate;
    iofuncs.read = io_read_safety_cage;
    iofuncs.close_ocb = io_close_rta_gate;

    if (resmgr_attach(dpp, &rattr, QNX_RTA_DEV_RTA_GATE, _FTYPE_ANY, 0, &cfuncs, &iofuncs, &g_attr_gate) == -1) {
        perror("rta_gate: resmgr_attach /dev/rta_gate");
        return 1;
    }
    if (resmgr_attach(dpp, &rattr, QNX_RTA_DEV_SAFETY_CAGE, _FTYPE_ANY, 0, &cfuncs, &iofuncs, &g_attr_cage) == -1) {
        perror("rta_gate: resmgr_attach /dev/safety_cage");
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
        perror("rta_gate: procmgr_ability");
        return 2;
    }

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    if (ctp == NULL) {
        perror("rta_gate: dispatch_context_alloc");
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
    qnx_rta_cage_state_t cage;
    qnx_rta_cage_init(&cage);
    qnx_rta_nav_state_t nav;
    memset(&nav, 0, sizeof(nav));
    nav.magic = QNX_RTA_ABI_MAGIC;
    nav.abi_version = QNX_RTA_ABI_VERSION;
    nav.tick_seq = 10u;
    nav.q_q30[0] = QNX_RTA_POL_QUAT_UNIT_Q30;
    nav.tilt_err_mrad[0] = 300;
    qnx_rta_ai_proposal_t adv;
    memset(&adv, 0, sizeof(adv));
    adv.magic = QNX_RTA_ABI_MAGIC;
    adv.abi_version = QNX_RTA_ABI_VERSION;
    adv.tick_seq = 10u;
    /* Unflagged adversarial torque: gate MUST detect mathematically without HALLUCINATE flag (verified) */
    adv.flags = QNX_RTA_PROP_FLAG_VALID;
    adv.torque_cmd_mnm[0] = 50000;
    qnx_rta_act_cmd_t cmd;
    rta_cbf_simplex_gate(&cage, &nav, &adv, 1, &cmd);
    printf("QNX_RTA_HOST_SIM_ONLY rta_gate mode=%u viol=%u tx=%d\n",
           cmd.rta_mode, cmd.safety_violations, cmd.torque_out_mnm[0]);
    return ((cmd.rta_mode == QNX_RTA_MODE_CBF_CLAMPED || cmd.rta_mode == QNX_RTA_MODE_SAFE_CAGE_FALLBACK)
            && cmd.torque_out_mnm[0] <= 0 && cmd.safety_violations == 0u) ? 0 : 1;
}
#else
#error "Compile under QNX SDP 8.0 (__QNX__) or pass -DQNX_RTA_HOST_SIM=1 for host CI only."
#endif
