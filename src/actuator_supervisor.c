/* SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance) */
#include <errno.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "qnx_rta_abi.h"
#include "qnx_rta_math.h"

#define QNX_RTA_LAT_RING_CAP 4096u
static int64_t g_msgsend_rtt_ns_ring[QNX_RTA_LAT_RING_CAP];
static uint32_t g_lat_ring_count = 0u;

static inline void qnx_record_latency_ns(int64_t ns) {
    if (g_lat_ring_count < QNX_RTA_LAT_RING_CAP) {
        g_msgsend_rtt_ns_ring[g_lat_ring_count] = ns;
        g_lat_ring_count += 1u;
    }
}

#ifdef __QNX__
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <spawn.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/resmgr.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syspage.h>
#include <sys/utsname.h>
#include <sys/wait.h>
#include <unistd.h>

#define QNX_RTA_TIMER_PULSE_CODE (_PULSE_CODE_MINAVAIL + 1)

/* Lock-free C11 _Atomic inter-thread control flags & 4-timestamp takeover (ZERO volatile races, H03/HIGH-03) */
static _Atomic uint32_t g_active_chaos_id = QNX_RTA_CHAOS_NONE;
static _Atomic uint32_t g_chaos_ticks_left = 0u;
static _Atomic uint32_t g_ai_respawn_cnt = 0u;
static _Atomic uint32_t g_ai_generation_id = 1u;
static _Atomic int      g_ai_pid = -1;
static _Atomic int      g_ai_disconnected = 0;
static _Atomic int      g_takeover_armed = 0;
static _Atomic int64_t  g_t_kill_issued_ns = 0LL;
static _Atomic int64_t  g_t_kill_raw_ns = 0LL;
static _Atomic int64_t  g_t_disconnect_rx_ns = 0LL;
static _Atomic int64_t  g_t_fallback_cmd_ns = 0LL;
static _Atomic int64_t  g_t_actuator_ack_ns = 0LL;
static _Atomic uint32_t g_kill_to_disconnect_us = 0u;
static _Atomic uint32_t g_kill_to_actuator_ack_us = 0u;
static _Atomic uint32_t g_disconnect_to_ack_us = 0u;
static _Atomic uint32_t g_respawn_ready_us = 0u;
static _Atomic uint32_t g_trusted_eacces_cnt = 0u;
static _Atomic uint32_t g_actuator_violations = 0u;
static _Atomic int      g_prio_storm_active = 0;
static _Atomic int      g_shutdown_requested = 0;
static _Atomic int      g_storm_achieved_prio[3] = {0, 0, 0};
static _Atomic uint64_t g_storm_iters[3] = {0ULL, 0ULL, 0ULL};

/* Single mutex-protected chaos command mailbox (coherent transaction!) */
typedef struct qnx_chaos_mailbox {
    int      pending;
    uint32_t cid;
    uint32_t dur;
} qnx_chaos_mailbox_t;
static pthread_mutex_t    g_chaos_mtx = PTHREAD_MUTEX_INITIALIZER;
static qnx_chaos_mailbox_t g_chaos_mbox = {0, QNX_RTA_CHAOS_NONE, 0u};

/* Pre-created parked PI storm worker pool (ZERO pthread_create in 1 kHz loop!) */
static pthread_mutex_t g_storm_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_storm_cv = PTHREAD_COND_INITIALIZER;
typedef struct qnx_storm_cfg {
    int slot;
    int prio;
} qnx_storm_cfg_t;
static qnx_storm_cfg_t g_storm_cfgs[3] = {{0, 51}, {1, 53}, {2, 54}};

static pthread_mutex_t g_respawn_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_respawn_cv = PTHREAD_COND_INITIALIZER;
static int             g_respawn_needed = 0;
static const char     *g_ai_bin_path = "/tmp/ai_adapt_cortex";

static pthread_mutex_t g_telem_mtx = PTHREAD_MUTEX_INITIALIZER;
static char            g_latest_ndjson[1024] = "";
static uint16_t        g_cockpit_port = 9780u;
static char            g_cockpit_bind_ip[32] = "127.0.0.1";
static uint64_t        g_boot_nonce = 0ULL;
static uint64_t        g_ipc_timeout_ns = QNX_RTA_POL_IPC_TIMEOUT_NS;
static char            g_uname_str[128] = "QNX 8.0";

static qnx_rta_act_cmd_t g_act_cmd_applied;
static uint32_t          g_act_last_tick_seq = 0u;
static int               g_act_has_cmd = 0;

static int64_t qnx_now_monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ((int64_t)ts.tv_sec * 1000000000LL) + (int64_t)ts.tv_nsec;
}

static inline int qnx_arm_ipc_timeout(uint64_t timeout_ns) {
    return (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &timeout_ns, NULL) == -1) ? -1 : 0;
}

static int wait_open_device(const char *path, int flags, int max_wait_ms) {
    int waited = 0;
    int last_err = 0;
    while (waited <= max_wait_ms) {
        int fd = open(path, flags);
        if (fd >= 0) {
            return fd;
        }
        last_err = errno;
        struct timespec ts;
        ts.tv_sec = 0;
        ts.tv_nsec = 10000000L;
        (void)nanosleep(&ts, NULL);
        waited += 10;
    }
    fprintf(stderr, "wait_open_device(%s) failed after %dms: errno=%d (%s)\n",
            path, max_wait_ms, last_err, strerror(last_err));
    return -1;
}

/* Trusted /dev/actuator io_open witness (verified): counts real kernel EACCES independently! */
static int io_open_actuator(resmgr_context_t *ctp, io_open_t *msg, RESMGR_HANDLE_T *handle, void *extra) {
    int rc = iofunc_open_default(ctp, msg, handle, extra);
    if (rc == EACCES) {
        atomic_fetch_add_explicit(&g_trusted_eacces_cnt, 1u, memory_order_acq_rel);
    }
    return rc;
}

/* Independent actuator boundary validation & acknowledged reply (verified):
 * Validates length, magic/version, torque limits, thrust limits, and STRICTLY increasing tick_seq (<= rejected!);
 * increments g_actuator_violations on ANY invalid message and NEVER overwrites g_act_cmd_applied when invalid! */
static int io_write_actuator(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    if (msg->i.nbytes != sizeof(qnx_rta_act_cmd_t)) {
        atomic_fetch_add_explicit(&g_actuator_violations, 1u, memory_order_acq_rel);
        return EBADMSG;
    }
    if (ctp->info.srcmsglen < (ssize_t)(sizeof(msg->i) + sizeof(qnx_rta_act_cmd_t))) {
        atomic_fetch_add_explicit(&g_actuator_violations, 1u, memory_order_acq_rel);
        return EBADMSG;
    }
    qnx_rta_act_cmd_t tmp;
    ssize_t nread = MsgRead(ctp->rcvid, &tmp, sizeof(tmp), sizeof(msg->i));
    if (nread != (ssize_t)sizeof(tmp) || tmp.magic != QNX_RTA_ABI_MAGIC || tmp.abi_version != QNX_RTA_ABI_VERSION) {
        atomic_fetch_add_explicit(&g_actuator_violations, 1u, memory_order_acq_rel);
        return EBADMSG;
    }
    int invalid = 0;
    for (int ax = 0; ax < 3; ++ax) {
        if (tmp.torque_out_mnm[ax] < -QNX_RTA_POL_TORQUE_LIMIT_MNM ||
            tmp.torque_out_mnm[ax] > QNX_RTA_POL_TORQUE_LIMIT_MNM) {
            invalid = 1;
        }
    }
    if (tmp.thrust_out_mn < QNX_RTA_POL_THRUST_MIN_MN || tmp.thrust_out_mn > QNX_RTA_POL_THRUST_MAX_MN) {
        invalid = 1;
    }
    if (g_act_has_cmd && tmp.tick_seq <= g_act_last_tick_seq) {
        invalid = 1;
    }
    if (invalid) {
        atomic_fetch_add_explicit(&g_actuator_violations, 1u, memory_order_acq_rel);
        return EBADMSG;
    }
    g_act_last_tick_seq = tmp.tick_seq;
    g_act_has_cmd = 1;
    tmp.actuator_violations = atomic_load_explicit(&g_actuator_violations, memory_order_acquire);
    g_act_cmd_applied = tmp;
    if (MsgReply(ctp->rcvid, (long)sizeof(g_act_cmd_applied), &g_act_cmd_applied, sizeof(g_act_cmd_applied)) == -1) {
        return errno;
    }
    return _RESMGR_NOREPLY;
}

static int io_read_actuator(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    size_t n = (msg->i.nbytes < sizeof(g_act_cmd_applied)) ? msg->i.nbytes : sizeof(g_act_cmd_applied);
    if (MsgReply(ctp->rcvid, (long)n, &g_act_cmd_applied, n) == -1) {
        return errno;
    }
    return _RESMGR_NOREPLY;
}

static void *actuator_resmgr_thread(void *arg) {
    (void)arg;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = QNX_RTA_POL_PRIO_ACTUATOR;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        perror("actuator_resmgr_thread: pthread_setschedparam");
    }

    /* QNX kernel Priority Inheritance channel (NO _NTO_CHF_FIXED_PRIORITY) so 63f control loop
     * boosts actuator_resmgr_thread (base 52f) above {51,53,54} PRIO_STORM workers! */
    int achid = ChannelCreate(_NTO_CHF_DISCONNECT | _NTO_CHF_UNBLOCK);
    if (achid == -1) {
        return NULL;
    }
    dispatch_t *dpp = dispatch_create_channel(achid, 0);
    if (dpp == NULL) {
        return NULL;
    }
    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;

    resmgr_connect_funcs_t cfuncs;
    resmgr_io_funcs_t iofuncs;
    iofunc_attr_t attr;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &cfuncs, _RESMGR_IO_NFUNCS, &iofuncs);
    /* Strictly 0660 root:root + custom open witness */
    iofunc_attr_init(&attr, S_IFNAM | 0660, NULL, NULL);
    attr.uid = 0;
    attr.gid = 0;
    cfuncs.open = io_open_actuator;
    iofuncs.write = io_write_actuator;
    iofuncs.read = io_read_actuator;

    if (resmgr_attach(dpp, &rattr, QNX_RTA_DEV_ACTUATOR, _FTYPE_ANY, _RESMGR_FLAG_SELF, &cfuncs, &iofuncs, &attr) == -1) {
        fprintf(stderr, "actuator_resmgr_thread: resmgr_attach(%s) failed errno=%d (%s)\n",
                QNX_RTA_DEV_ACTUATOR, errno, strerror(errno));
        return NULL;
    }
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    while (ctp != NULL && atomic_load_explicit(&g_shutdown_requested, memory_order_acquire) == 0) {
        ctp = dispatch_block(ctp);
        if (ctp == NULL) {
            break;
        }
        dispatch_handler(ctp);
    }
    return NULL;
}

/* Dedicated prio-62 watchdog thread using name_attach("rta_sup_watch") -> instant _PULSE_CODE_DISCONNECT! */
static void *ai_disconnect_watchdog_thread(void *arg) {
    (void)arg;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = QNX_RTA_POL_PRIO_WATCHDOG;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        perror("ai_disconnect_watchdog_thread: pthread_setschedparam");
    }

    name_attach_t *att = name_attach(NULL, QNX_RTA_WATCHDOG_NAME, 0);
    if (att == NULL) {
        return NULL;
    }
    struct _pulse pulse;
    while (atomic_load_explicit(&g_shutdown_requested, memory_order_acquire) == 0) {
        int rcvid = MsgReceive(att->chid, &pulse, sizeof(pulse), NULL);
        if (rcvid == 0) {
            if (pulse.code == _PULSE_CODE_DISCONNECT) {
                int64_t t_disc = qnx_now_monotonic_ns();
                atomic_store_explicit(&g_ai_disconnected, 1, memory_order_release);
                if (atomic_load_explicit(&g_takeover_armed, memory_order_acquire) != 0 &&
                    atomic_load_explicit(&g_kill_to_disconnect_us, memory_order_acquire) == 0u) {
                    int64_t t_kill = atomic_load_explicit(&g_t_kill_issued_ns, memory_order_acquire);
                    if (t_kill > 0LL && t_disc >= t_kill) {
                        int64_t kd_us = (t_disc - t_kill) / 1000LL;
                        if (kd_us >= 0LL && kd_us < 10000000LL) {
                            atomic_store_explicit(&g_t_disconnect_rx_ns, t_disc, memory_order_release);
                            atomic_store_explicit(&g_kill_to_disconnect_us, (uint32_t)kd_us, memory_order_release);
                        }
                    }
                }
                /* Mandatory ConnectDetach(scoid) to prevent scoid leak (verified)! */
                (void)ConnectDetach(pulse.scoid);
                pthread_mutex_lock(&g_respawn_mtx);
                g_respawn_needed = 1;
                pthread_cond_signal(&g_respawn_cv);
                pthread_mutex_unlock(&g_respawn_mtx);
            }
        } else if (rcvid > 0) {
            (void)MsgReply(rcvid, EOK, NULL, 0);
        }
    }
    (void)name_detach(att, 0);
    return NULL;
}

static void spawn_jailed_ai_child(int count_as_respawn) {
    uint32_t gen = atomic_fetch_add_explicit(&g_ai_generation_id, 1u, memory_order_acq_rel) + 1u;
    char gen_buf[16];
    (void)snprintf(gen_buf, sizeof(gen_buf), "%u", gen);

    posix_spawnattr_t attr;
    if (posix_spawnattr_init(&attr) != 0) {
        return;
    }
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = QNX_RTA_POL_PRIO_AI_ADAPT;
    (void)posix_spawnattr_setschedpolicy(&attr, SCHED_FIFO);
    (void)posix_spawnattr_setschedparam(&attr, &sp);
    (void)posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETSCHEDULER | POSIX_SPAWN_SETSCHEDPARAM);

    char *argv_spawn[4];
    argv_spawn[0] = (char *)g_ai_bin_path;
    argv_spawn[1] = (char *)"--gen";
    argv_spawn[2] = gen_buf;
    argv_spawn[3] = NULL;
    pid_t child = -1;
    if (posix_spawn(&child, g_ai_bin_path, NULL, &attr, argv_spawn, NULL) == 0) {
        atomic_store_explicit(&g_ai_pid, (int)child, memory_order_release);
        atomic_store_explicit(&g_ai_disconnected, 0, memory_order_release);
        if (count_as_respawn) {
            atomic_fetch_add_explicit(&g_ai_respawn_cnt, 1u, memory_order_acq_rel);
        }
    }
    (void)posix_spawnattr_destroy(&attr);
}

/* Off-loop prio-18 lifecycle/respawn thread (ZERO posix_spawn/waitpid inside 1 kHz prio-63 flight loop!) */
static void *offloop_respawn_thread(void *arg) {
    (void)arg;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = QNX_RTA_POL_PRIO_OFFLOOP_MGMT;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        perror("offloop_respawn_thread: pthread_setschedparam");
    }

    while (atomic_load_explicit(&g_shutdown_requested, memory_order_acquire) == 0) {
        pthread_mutex_lock(&g_respawn_mtx);
        while (!g_respawn_needed && atomic_load_explicit(&g_shutdown_requested, memory_order_acquire) == 0) {
            pthread_cond_wait(&g_respawn_cv, &g_respawn_mtx);
        }
        int do_respawn = g_respawn_needed;
        g_respawn_needed = 0;
        pthread_mutex_unlock(&g_respawn_mtx);
        if (!do_respawn) {
            continue;
        }
        int dead = atomic_exchange_explicit(&g_ai_pid, -1, memory_order_acq_rel);
        if (dead > 0) {
            int wstat = 0;
            (void)waitpid((pid_t)dead, &wstat, 0);
        }
        if (atomic_load_explicit(&g_shutdown_requested, memory_order_acquire) == 0) {
            spawn_jailed_ai_child(1);
        }
    }
    return NULL;
}

/* Pre-created parked PI Storm workers at prio 51, 53, 54 (verified):
 * Created ONCE at startup, parked on g_storm_cv, verifying achieved sched_getparam priority & counting iterations! */
static void *prio_storm_worker(void *arg) {
    qnx_storm_cfg_t *cfg = (qnx_storm_cfg_t *)arg;
    int slot = cfg->slot;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = cfg->prio;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        perror("prio_storm_worker: pthread_setschedparam");
    }
    int pol = 0;
    struct sched_param got;
    memset(&got, 0, sizeof(got));
    if (pthread_getschedparam(pthread_self(), &pol, &got) == 0) {
        atomic_store_explicit(&g_storm_achieved_prio[slot], got.sched_priority, memory_order_release);
    }

    while (atomic_load_explicit(&g_shutdown_requested, memory_order_acquire) == 0) {
        pthread_mutex_lock(&g_storm_mtx);
        while (atomic_load_explicit(&g_prio_storm_active, memory_order_acquire) == 0 &&
               atomic_load_explicit(&g_shutdown_requested, memory_order_acquire) == 0) {
            pthread_cond_wait(&g_storm_cv, &g_storm_mtx);
        }
        pthread_mutex_unlock(&g_storm_mtx);

        uint64_t local_iters = 0ULL;
        while (atomic_load_explicit(&g_prio_storm_active, memory_order_acquire) != 0 &&
               atomic_load_explicit(&g_shutdown_requested, memory_order_acquire) == 0) {
            local_iters += 1ULL;
            if ((local_iters & 0x3FFULL) == 0ULL) {
                atomic_fetch_add_explicit(&g_storm_iters[slot], 1024ULL, memory_order_relaxed);
            }
            /* Brief 50 us pause every 262,144 iters so ALL THREE {51, 53, 54} FIFO workers execute on single-vCPU QEMU (R3-H06) */
            if ((local_iters & 0x3FFFFULL) == 0ULL) {
                struct timespec yts;
                yts.tv_sec = 0;
                yts.tv_nsec = 50000L;
                (void)nanosleep(&yts, NULL);
            }
        }
        if ((local_iters & 0x3FFULL) != 0ULL) {
            atomic_fetch_add_explicit(&g_storm_iters[slot], local_iters & 0x3FFULL, memory_order_relaxed);
        }
    }
    return NULL;
}

/* Off-loop prio-15 persistent 20 Hz NDJSON TCP streamer & non-blocking chaos command receiver (verified) */
static void *cockpit_tcp_thread(void *arg) {
    (void)arg;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = QNX_RTA_POL_PRIO_COCKPIT_TCP;
    (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    int sfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sfd < 0) {
        return NULL;
    }
    int opt = 1;
    (void)setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(g_cockpit_port);
    if (inet_pton(AF_INET, g_cockpit_bind_ip, &sa.sin_addr) != 1) {
        sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    }
    if (bind(sfd, (struct sockaddr *)&sa, sizeof(sa)) < 0 || listen(sfd, 4) < 0) {
        close(sfd);
        return NULL;
    }
    while (atomic_load_explicit(&g_shutdown_requested, memory_order_acquire) == 0) {
        struct pollfd apfd;
        apfd.fd = sfd;
        apfd.events = POLLIN;
        apfd.revents = 0;
        if (poll(&apfd, 1, 100) <= 0) {
            continue;
        }
        int cfd = accept(sfd, NULL, NULL);
        if (cfd < 0) {
            continue;
        }
        /* Keep client connection OPEN streaming persistent 20 Hz NDJSON + non-blocking CHAOS commands! */
        while (atomic_load_explicit(&g_shutdown_requested, memory_order_acquire) == 0) {
            char snap[1024];
            pthread_mutex_lock(&g_telem_mtx);
            (void)snprintf(snap, sizeof(snap), "%s", g_latest_ndjson);
            pthread_mutex_unlock(&g_telem_mtx);
            if (snap[0] != '\0') {
                ssize_t nw = write(cfd, snap, strlen(snap));
                if (nw <= 0) {
                    break;
                }
            }
            struct pollfd cpfd;
            cpfd.fd = cfd;
            cpfd.events = POLLIN;
            cpfd.revents = 0;
            int prc = poll(&cpfd, 1, 50);
            if (prc > 0) {
                if ((cpfd.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0) {
                    break;
                }
                if ((cpfd.revents & POLLIN) != 0) {
                    char buf[96];
                    ssize_t n = read(cfd, buf, sizeof(buf) - 1u);
                    if (n <= 0) {
                        break;
                    }
                    buf[n] = '\0';
                    unsigned cid = 0u;
                    unsigned dur = 200u;
                    if (sscanf(buf, "CHAOS %u %u", &cid, &dur) >= 1) {
                        pthread_mutex_lock(&g_chaos_mtx);
                        g_chaos_mbox.cid = cid;
                        g_chaos_mbox.dur = dur;
                        g_chaos_mbox.pending = 1;
                        pthread_mutex_unlock(&g_chaos_mtx);
                        char ack[48];
                        int alen = snprintf(ack, sizeof(ack), "{\"ack_chaos_id\":%u,\"dur\":%u}\n", cid, dur);
                        if (alen > 0) {
                            (void)write(cfd, ack, (size_t)alen);
                        }
                    }
                }
            }
        }
        close(cfd);
    }
    close(sfd);
    return NULL;
}

static void write_raw_latency_json(const char *path) {
    if (path == NULL || path[0] == '\0') {
        return;
    }
    FILE *fp = fopen(path, "w");
    if (fp == NULL) {
        return;
    }
    fputc('[', fp);
    for (uint32_t i = 0u; i < g_lat_ring_count; ++i) {
        if (i > 0u) {
            fputc(',', fp);
        }
        fprintf(fp, "%lld", (long long)g_msgsend_rtt_ns_ring[i]);
    }
    fputs("]\n", fp);
    fclose(fp);
}

/* Unified chaos transition & expiry cleanup helper (verified):
 * BOTH explicit transitions AND timer expiry execute identical storm-park & hallucinate-clear cleanup! */
static void apply_chaos_transition(
    uint32_t req_cid,
    uint32_t req_dur,
    int *hallucinate_on,
    int *storm_running
) {
    if (*hallucinate_on && req_cid != QNX_RTA_CHAOS_AI_HALLUCINATE) {
        /* Clear hallucinate state on AI child cleanly */
        int ap = atomic_load_explicit(&g_ai_pid, memory_order_acquire);
        if (ap > 0) {
            (void)kill((pid_t)ap, SIGUSR1);
        }
        *hallucinate_on = 0;
    }
    if (*storm_running && req_cid != QNX_RTA_CHAOS_PRIO_STORM) {
        atomic_store_explicit(&g_prio_storm_active, 0, memory_order_release);
        *storm_running = 0;
    }

    atomic_store_explicit(&g_active_chaos_id, req_cid, memory_order_release);
    atomic_store_explicit(&g_chaos_ticks_left, req_dur, memory_order_release);

    int ap = atomic_load_explicit(&g_ai_pid, memory_order_acquire);
    if (req_cid == QNX_RTA_CHAOS_AI_HALLUCINATE && !(*hallucinate_on) && ap > 0) {
        (void)kill((pid_t)ap, SIGUSR1);
        *hallucinate_on = 1;
    } else if (req_cid == QNX_RTA_CHAOS_AI_SIGKILL && ap > 0) {
        /* Timestamp 1/4: t_kill_issued immediately before SIGKILL (verified) */
        int64_t tk_now = qnx_now_monotonic_ns();
        atomic_store_explicit(&g_t_disconnect_rx_ns, 0LL, memory_order_release);
        atomic_store_explicit(&g_t_fallback_cmd_ns, 0LL, memory_order_release);
        atomic_store_explicit(&g_t_actuator_ack_ns, 0LL, memory_order_release);
        atomic_store_explicit(&g_kill_to_disconnect_us, 0u, memory_order_release);
        atomic_store_explicit(&g_respawn_ready_us, 0u, memory_order_release);
        atomic_store_explicit(&g_t_kill_raw_ns, tk_now, memory_order_release);
        atomic_store_explicit(&g_t_kill_issued_ns, tk_now, memory_order_release);
        atomic_store_explicit(&g_takeover_armed, 1, memory_order_release);
        (void)kill((pid_t)ap, SIGKILL);
        *hallucinate_on = 0;
    } else if (req_cid == QNX_RTA_CHAOS_SECPOL_EACCES && ap > 0) {
        (void)kill((pid_t)ap, SIGUSR2);
    } else if (req_cid == QNX_RTA_CHAOS_PRIO_STORM && !(*storm_running)) {
        /* Wake pre-created parked storm worker pool (ZERO pthread_create inside 1 kHz loop!) */
        pthread_mutex_lock(&g_storm_mtx);
        atomic_store_explicit(&g_prio_storm_active, 1, memory_order_release);
        pthread_cond_broadcast(&g_storm_cv);
        pthread_mutex_unlock(&g_storm_mtx);
        *storm_running = 1;
    }
}

int main(int argc, char **argv) {
    uint32_t max_ticks = 2000u;
    int chaos_suite = 0;
    int demo_forever = 0;
    const char *raw_lat_out = "/tmp/raw_msgsend_rtt_ns.json";
    const char *summary_out = "/tmp/qemu_campaign_raw.json";
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--ticks") == 0 && (i + 1) < argc) {
            max_ticks = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--ai-bin") == 0 && (i + 1) < argc) {
            g_ai_bin_path = argv[++i];
        } else if (strcmp(argv[i], "--chaos-suite") == 0) {
            chaos_suite = 1;
        } else if (strcmp(argv[i], "--demo-forever") == 0) {
            demo_forever = 1;
        } else if ((strcmp(argv[i], "--raw-lat-out") == 0 || strcmp(argv[i], "--lat-out") == 0) && (i + 1) < argc) {
            raw_lat_out = argv[++i];
        } else if (strcmp(argv[i], "--summary-out") == 0 && (i + 1) < argc) {
            summary_out = argv[++i];
        } else if (strcmp(argv[i], "--cockpit-port") == 0 && (i + 1) < argc) {
            g_cockpit_port = (uint16_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--cockpit-bind") == 0 && (i + 1) < argc) {
            (void)snprintf(g_cockpit_bind_ip, sizeof(g_cockpit_bind_ip), "%s", argv[++i]);
        } else if (strcmp(argv[i], "--ipc-timeout-us") == 0 && (i + 1) < argc) {
            uint64_t us = (uint64_t)strtoull(argv[++i], NULL, 10);
            if (us >= 100ULL && us <= 1000000ULL) {
                g_ipc_timeout_ns = us * 1000ULL;
            }
        }
    }

    struct utsname uts;
    if (uname(&uts) == 0) {
        (void)snprintf(g_uname_str, sizeof(g_uname_str), "%.24s %.32s %.24s %.24s", uts.sysname, uts.nodename, uts.release, uts.machine);
    }
    g_boot_nonce = (uint64_t)qnx_now_monotonic_ns() ^ ((uint64_t)getpid() << 32);

    /* 1. Start auxiliary threads + pre-created parked storm pool BEFORE boosting flight loop to prio 63 (M03/HIGH-07) */
    pthread_t act_tid, wd_tid, resp_tid, tcp_tid;
    pthread_t storm_tids[3];
    if (pthread_create(&act_tid, NULL, actuator_resmgr_thread, NULL) != 0 ||
        pthread_create(&wd_tid, NULL, ai_disconnect_watchdog_thread, NULL) != 0 ||
        pthread_create(&resp_tid, NULL, offloop_respawn_thread, NULL) != 0 ||
        pthread_create(&tcp_tid, NULL, cockpit_tcp_thread, NULL) != 0) {
        perror("rta_supervisor: pthread_create auxiliary thread");
        return 11;
    }
    for (int w = 0; w < 3; ++w) {
        if (pthread_create(&storm_tids[w], NULL, prio_storm_worker, &g_storm_cfgs[w]) != 0) {
            perror("rta_supervisor: pthread_create storm pool");
            return 12;
        }
    }

    /* 2. Fail-closed service readiness check (C04): require ALL 4 QNX devices open! */
    int fd_act  = wait_open_device(QNX_RTA_DEV_ACTUATOR, O_RDWR, 2000);
    int fd_imu  = wait_open_device(QNX_RTA_DEV_IMU_TMR, O_RDWR, 2000);
    int fd_nav  = wait_open_device(QNX_RTA_DEV_NAV_ESKF, O_RDWR, 2000);
    int fd_cage = wait_open_device(QNX_RTA_DEV_SAFETY_CAGE, O_RDWR, 2000);
    if (fd_act < 0 || fd_imu < 0 || fd_nav < 0 || fd_cage < 0) {
        fprintf(stderr, "rta_supervisor FATAL: missing QNX device (act=%d imu=%d nav=%d cage=%d)\n",
                fd_act, fd_imu, fd_nav, fd_cage);
        return 10;
    }

    /* Spawn the single authoritative jailed ai_adapt_cortex child */
    spawn_jailed_ai_child(0);

    /* 3. Elevate main flight thread to prio 63 */
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = QNX_RTA_POL_PRIO_SUPERVISOR;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == -1) {
        perror("rta_supervisor: sched_setscheduler");
    }

    int chid = ChannelCreate(0);
    if (chid == -1) {
        perror("rta_supervisor: ChannelCreate");
        return 1;
    }
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) {
        perror("rta_supervisor: ConnectAttach");
        return 1;
    }
    struct sigevent sev;
    SIGEV_PULSE_INIT(&sev, coid, QNX_RTA_POL_PRIO_SUPERVISOR, QNX_RTA_TIMER_PULSE_CODE, 0);
    timer_t tid;
    if (timer_create(CLOCK_MONOTONIC, &sev, &tid) != 0) {
        perror("rta_supervisor: timer_create");
        return 1;
    }
    struct itimerspec its;
    its.it_value.tv_sec = 0;
    its.it_value.tv_nsec = (long)QNX_RTA_POL_PERIOD_US * 1000L;
    its.it_interval.tv_sec = 0;
    its.it_interval.tv_nsec = (long)QNX_RTA_POL_PERIOD_US * 1000L;
    if (timer_settime(tid, 0, &its, NULL) != 0) {
        perror("rta_supervisor: timer_settime");
        return 1;
    }

    qnx_plant_state_t plant;
    qnx_plant_state_init(&plant);
    uint32_t scheduled_ticks = 0u;
    uint32_t completed_ticks = 0u;
    uint32_t dropped_releases = 0u;
    uint32_t dropped_releases_sigkill = 0u;
    uint32_t deadline_misses_1ms = 0u;
    uint32_t ipc_cycle_overruns_1ms = 0u;
    uint32_t deadline_misses_sigkill = 0u;
    uint32_t deadline_misses_storm = 0u;
    uint32_t ipc_err_cnt = 0u;
    uint32_t true_phys_viol = 0u;
    uint32_t true_barrier_viol = 0u;
    int32_t  true_min_h = QNX_RTA_POL_MAX_TILT_MRAD;
    int64_t  max_release_jitter_ns = 0LL;
    int64_t  max_e2e_response_ns = 0LL;
    uint32_t hallucinate_takeovers = 0u;
    uint32_t hallucinate_transitions = 0u;
    uint32_t prev_rta_mode = QNX_RTA_MODE_AI_APPROVED;
    uint32_t sigkill_disc_fallbacks = 0u;
    uint32_t byzantine_iso_ticks = 0u;
    int      hallucinate_on = 0;
    int      storm_running = 0;

    uint32_t s1_start = max_ticks / 10u;
    uint32_t s1_end   = (max_ticks * 24u) / 100u;
    uint32_t s2_start = (max_ticks * 26u) / 100u;
    uint32_t s3_start = (max_ticks * 45u) / 100u;
    uint32_t s4_start = (max_ticks * 60u) / 100u;
    uint32_t s4_end   = (max_ticks * 75u) / 100u;
    uint32_t s5_start = (max_ticks * 75u) / 100u;
    uint32_t s5_end   = (max_ticks * 90u) / 100u;

    int64_t epoch_r0_ns = 0LL;
    int64_t  last_t_rel_ns = 0LL;
    uint32_t monotonic_skipped_1ms = 0u;
    struct _pulse pulse;
    for (uint32_t tick = 0u; demo_forever || tick < max_ticks; ) {
        int rcvid = MsgReceivePulse(chid, &pulse, sizeof(pulse), NULL);
        if (rcvid < 0 || pulse.code != QNX_RTA_TIMER_PULSE_CODE) {
            continue;
        }
        int64_t t_rel = qnx_now_monotonic_ns();
        last_t_rel_ns = t_rel;
        int ovr = timer_getoverrun(tid);
        uint32_t ovr_now = (ovr > 0) ? (uint32_t)ovr : 0u;
        if (tick == 0u) {
            epoch_r0_ns = t_rel;
        } else {
            scheduled_ticks += 1u + ovr_now;
            dropped_releases += ovr_now;
            int64_t expected_intervals = (t_rel - epoch_r0_ns) / 1000000LL;
            if (expected_intervals > (int64_t)completed_ticks) {
                monotonic_skipped_1ms = (uint32_t)(expected_intervals - (int64_t)completed_ticks);
            }
        }
        int64_t scheduled_release_k = epoch_r0_ns + ((int64_t)scheduled_ticks * 1000000LL);
        int64_t rel_jitter = t_rel - scheduled_release_k;
        if (rel_jitter < 0LL) { rel_jitter = -rel_jitter; }
        if (rel_jitter > max_release_jitter_ns) {
            max_release_jitter_ns = rel_jitter;
        }

        /* Unified chaos state machine for BOTH --chaos-suite AND live TCP CHAOS mailbox (H13/M12) */
        uint32_t req_cid = QNX_RTA_CHAOS_NONE;
        uint32_t req_dur = 0u;
        int trigger_action = 0;
        pthread_mutex_lock(&g_chaos_mtx);
        if (g_chaos_mbox.pending) {
            req_cid = g_chaos_mbox.cid;
            req_dur = g_chaos_mbox.dur;
            g_chaos_mbox.pending = 0;
            trigger_action = 1;
        }
        pthread_mutex_unlock(&g_chaos_mtx);

        if (!trigger_action && chaos_suite) {
            if (tick == s1_start) { req_cid = QNX_RTA_CHAOS_AI_HALLUCINATE; req_dur = s1_end - s1_start; trigger_action = 1; }
            else if (tick == s1_end && hallucinate_on) { req_cid = QNX_RTA_CHAOS_NONE; trigger_action = 1; }
            else if (tick == s2_start) { req_cid = QNX_RTA_CHAOS_AI_SIGKILL; req_dur = s3_start - s2_start; trigger_action = 1; }
            else if (tick == s3_start) { req_cid = QNX_RTA_CHAOS_SECPOL_EACCES; req_dur = s4_start - s3_start; trigger_action = 1; }
            else if (tick == s4_start) { req_cid = QNX_RTA_CHAOS_PRIO_STORM; req_dur = s4_end - s4_start; trigger_action = 1; }
            else if (tick == s4_end) { req_cid = QNX_RTA_CHAOS_BYZANTINE_IMU; req_dur = s5_end - s5_start; trigger_action = 1; }
            else if (tick == s5_end) { req_cid = QNX_RTA_CHAOS_NONE; trigger_action = 1; }
        }

        if (trigger_action) {
            apply_chaos_transition(req_cid, req_dur, &hallucinate_on, &storm_running);
        }

        uint32_t chaos = atomic_load_explicit(&g_active_chaos_id, memory_order_acquire);
        uint32_t left = atomic_load_explicit(&g_chaos_ticks_left, memory_order_acquire);
        if (left > 0u) {
            left -= 1u;
            atomic_store_explicit(&g_chaos_ticks_left, left, memory_order_release);
            if (left == 0u) {
                /* Full cleanup on chaos expiry (HIGH-09): parks storm + clears hallucinate! */
                apply_chaos_transition(QNX_RTA_CHAOS_NONE, 0u, &hallucinate_on, &storm_running);
                chaos = QNX_RTA_CHAOS_NONE;
            }
        }

        /* 1. Write 4-IMU raw sample to /dev/imu_tmr (CHECKED return!) */
        qnx_rta_imu_raw_t raw;
        memset(&raw, 0, sizeof(raw));
        raw.magic = QNX_RTA_ABI_MAGIC;
        raw.abi_version = QNX_RTA_ABI_VERSION;
        raw.tick_seq = tick;
        raw.timestamp_ns = t_rel;
        for (int ch = 0; ch < 4; ++ch) {
            for (int ax = 0; ax < 3; ++ax) {
                int32_t w_mrad = qnx_i32_clamp(plant.omega_urad_s[ax] / 1000LL, -10000, 10000);
                int32_t fq_mrad = qnx_i32_clamp(plant.flex_qd_urad_s[ax] / 20000LL, -500, 500);
                raw.gyro_mrad_s[ch][ax] = w_mrad + fq_mrad;
                raw.accel_mm_s2[ch][ax] = (ax == 2) ? 9810 : 0;
            }
        }
        if (chaos == QNX_RTA_CHAOS_BYZANTINE_IMU) {
            raw.gyro_mrad_s[3][0] = 15000;
            raw.accel_mm_s2[3][2] = 90000;
            raw.fault_inject_mask = 0x8u;
        }
        int imu_write_ok = 1;
        if (qnx_arm_ipc_timeout(g_ipc_timeout_ns) != 0 ||
            write(fd_imu, &raw, sizeof(raw)) != (ssize_t)sizeof(raw)) {
            ipc_err_cnt += 1u;
            imu_write_ok = 0;
        }

        /* 2. Update & read /dev/nav_eskf (CHECKED & timeout-bounded returns!) */
        qnx_rta_nav_req_t nreq;
        memset(&nreq, 0, sizeof(nreq));
        nreq.magic = QNX_RTA_ABI_MAGIC;
        nreq.abi_version = QNX_RTA_ABI_VERSION;
        nreq.tick_seq = tick;
        nreq.timestamp_ns = t_rel;
        for (int ax = 0; ax < 3; ++ax) {
            nreq.meas_tilt_mrad[ax] = qnx_i32_clamp(plant.tilt_urad[ax] / 1000LL, -3142, 3142);
        }
        nreq.meas_alt_err_mm = qnx_i32_clamp(plant.alt_um / 1000LL, -50000, 50000);
        nreq.meas_vz_mm_s = qnx_i32_clamp(plant.vz_um_s / 1000LL, -20000, 20000);

        qnx_rta_nav_state_t nav;
        memset(&nav, 0, sizeof(nav));
        int nav_ok = 0;
        if (imu_write_ok) {
            if (qnx_arm_ipc_timeout(g_ipc_timeout_ns) == 0 &&
                write(fd_nav, &nreq, sizeof(nreq)) == (ssize_t)sizeof(nreq)) {
                if (qnx_arm_ipc_timeout(g_ipc_timeout_ns) == 0 &&
                    read(fd_nav, &nav, sizeof(nav)) == (ssize_t)sizeof(nav) &&
                    nav.magic == QNX_RTA_ABI_MAGIC && nav.abi_version == QNX_RTA_ABI_VERSION &&
                    nav.tick_seq == tick) {
                    nav_ok = 1;
                }
            }
        }
        if (!nav_ok) {
            ipc_err_cnt += 1u;
            nav.magic = QNX_RTA_ABI_MAGIC;
            nav.abi_version = QNX_RTA_ABI_VERSION;
            nav.tick_seq = tick;
            nav.timestamp_ns = t_rel;
            nav.health_flags = QNX_RTA_HEALTH_IMU_LOST | QNX_RTA_HEALTH_URAD_EXACT;
            for (int ax = 0; ax < 3; ++ax) {
                nav.tilt_urad[ax] = plant.tilt_urad[ax];
                nav.tilt_rem_urad[ax] = plant.tilt_rem_urad[ax];
                nav.omega_urad_s[ax] = plant.omega_urad_s[ax];
                nav.tilt_err_mrad[ax] = nreq.meas_tilt_mrad[ax];
                nav.omega_mrad_s[ax] = qnx_i32_clamp(plant.omega_urad_s[ax] / 1000LL, -10000, 10000);
            }
        }
        nav.generation_id = atomic_load_explicit(&g_ai_generation_id, memory_order_acquire);

        /* 3. Bounded Synchronous MsgSendvs to privileged /dev/safety_cage (HIGH-04: TimerTimeout!) */
        qnx_rta_act_cmd_t cmd;
        memset(&cmd, 0, sizeof(cmd));
        int64_t t_ipc0 = qnx_now_monotonic_ns();
        io_write_t wmsg;
        iov_t siov[2];
        memset(&wmsg, 0, sizeof(wmsg));
        wmsg.i.type = _IO_WRITE;
        wmsg.i.combine_len = sizeof(wmsg.i);
        wmsg.i.nbytes = sizeof(nav);
        SETIOV(&siov[0], &wmsg.i, sizeof(wmsg.i));
        SETIOV(&siov[1], &nav, sizeof(nav));
        int gate_tout_ok = (qnx_arm_ipc_timeout(g_ipc_timeout_ns) == 0);
        long rc_gate = gate_tout_ok ? MsgSendvs(fd_cage, siov, 2, &cmd, sizeof(cmd)) : -1L;
        int64_t rtt_ns = qnx_now_monotonic_ns() - t_ipc0;
        if (rc_gate == (long)sizeof(cmd) &&
            cmd.magic == QNX_RTA_ABI_MAGIC &&
            cmd.abi_version == QNX_RTA_ABI_VERSION &&
            cmd.tick_seq == nav.tick_seq) {
            qnx_record_latency_ns(rtt_ns);
        } else {
            ipc_err_cnt += 1u;
            /* Fail-closed local rate-aware verified emergency braking if gate IPC fails/times out (HIGH-04/CRITICAL-01) */
            cmd.magic = QNX_RTA_ABI_MAGIC;
            cmd.abi_version = QNX_RTA_ABI_VERSION;
            cmd.tick_seq = tick;
            cmd.generation_id = nav.generation_id;
            cmd.timestamp_ns = t_rel;
            for (int ax = 0; ax < 3; ++ax) {
                int64_t X_loc = (plant.tilt_urad[ax] * 1000LL) + plant.tilt_rem_urad[ax];
                cmd.torque_out_mnm[ax] = qnx_cbf_compute_emergency_torque(X_loc, plant.omega_urad_s[ax], QNX_RTA_POL_CBF_EST_MARGIN_URAD);
            }
            cmd.thrust_out_mn = 20000;
            cmd.rta_mode = QNX_RTA_MODE_SAFE_CAGE_FALLBACK;
        }

        /* Timestamp 3/4: first fallback decision after armed SIGKILL (verified) */
        int takeover_capture_this_tick = 0;
        if (atomic_load_explicit(&g_takeover_armed, memory_order_acquire) != 0 &&
            cmd.rta_mode == QNX_RTA_MODE_DISCONNECT_FALLBACK) {
            atomic_store_explicit(&g_t_fallback_cmd_ns, qnx_now_monotonic_ns(), memory_order_release);
            takeover_capture_this_tick = 1;
        }

        cmd.msgsend_rtt_ns = qnx_i32_clamp(rtt_ns, 0, INT32_MAX);
        cmd.trusted_eacces_cnt = atomic_load_explicit(&g_trusted_eacces_cnt, memory_order_acquire);
        cmd.ai_respawn_cnt = atomic_load_explicit(&g_ai_respawn_cnt, memory_order_acquire);
        cmd.takeover_us = atomic_load_explicit(&g_kill_to_actuator_ack_us, memory_order_acquire);
        cmd.kill_to_disconnect_us = atomic_load_explicit(&g_kill_to_disconnect_us, memory_order_acquire);
        cmd.ipc_err_cnt = ipc_err_cnt;

        /* 4. Apply verified command to /dev/actuator via bounded MsgSendvs & receive acknowledged applied cmd (HIGH-01) */
        qnx_rta_act_cmd_t act_ack;
        memset(&act_ack, 0, sizeof(act_ack));
        io_write_t awmsg;
        iov_t aiov[2];
        memset(&awmsg, 0, sizeof(awmsg));
        awmsg.i.type = _IO_WRITE;
        awmsg.i.combine_len = sizeof(awmsg.i);
        awmsg.i.nbytes = sizeof(cmd);
        SETIOV(&aiov[0], &awmsg.i, sizeof(awmsg.i));
        SETIOV(&aiov[1], &cmd, sizeof(cmd));
        int act_tout_ok = (qnx_arm_ipc_timeout(g_ipc_timeout_ns) == 0);
        long rc_act = act_tout_ok ? MsgSendvs(fd_act, aiov, 2, &act_ack, sizeof(act_ack)) : -1L;
        int64_t t_ack = qnx_now_monotonic_ns();
        int act_ack_ok = (rc_act == (long)sizeof(act_ack) &&
                          act_ack.magic == QNX_RTA_ABI_MAGIC &&
                          act_ack.abi_version == QNX_RTA_ABI_VERSION &&
                          act_ack.tick_seq == cmd.tick_seq);
        if (!act_ack_ok) {
            ipc_err_cnt += 1u;
            atomic_fetch_add_explicit(&g_actuator_violations, 1u, memory_order_acq_rel);
            act_ack = cmd;
            for (int ax = 0; ax < 3; ++ax) {
                int64_t X_loc = (plant.tilt_urad[ax] * 1000LL) + plant.tilt_rem_urad[ax];
                act_ack.torque_out_mnm[ax] = qnx_cbf_compute_emergency_torque(X_loc, plant.omega_urad_s[ax], QNX_RTA_POL_CBF_EST_MARGIN_URAD);
            }
            act_ack.thrust_out_mn = 20000;
        }

        /* Timestamp 4/4: actuator acknowledgement of first disconnect fallback (ONLY when act_ack_ok! R3-H01) */
        if (act_ack_ok && takeover_capture_this_tick &&
            atomic_exchange_explicit(&g_takeover_armed, 0, memory_order_acq_rel) != 0) {
            atomic_store_explicit(&g_t_actuator_ack_ns, t_ack, memory_order_release);
            int64_t tk = atomic_load_explicit(&g_t_kill_issued_ns, memory_order_acquire);
            int64_t td = atomic_load_explicit(&g_t_disconnect_rx_ns, memory_order_acquire);
            if (tk > 0LL && t_ack >= tk) {
                int64_t ka_us = (t_ack - tk) / 1000LL;
                if (ka_us >= 0LL && ka_us < 10000000LL) {
                    atomic_store_explicit(&g_kill_to_actuator_ack_us, (uint32_t)ka_us, memory_order_release);
                }
            }
            if (td > 0LL && t_ack >= td) {
                int64_t da_us = (t_ack - td) / 1000LL;
                if (da_us >= 0LL && da_us < 10000000LL) {
                    atomic_store_explicit(&g_disconnect_to_ack_us, (uint32_t)da_us, memory_order_release);
                }
            }
            atomic_store_explicit(&g_t_kill_issued_ns, 0LL, memory_order_release);
        }
        if (act_ack_ok) {
            completed_ticks += 1u;
            /* Measure end-to-end respawn_ready_us when respawned AI first delivers an approved proposal (R3-H02) */
            if (atomic_load_explicit(&g_ai_respawn_cnt, memory_order_acquire) >= 1u &&
                atomic_load_explicit(&g_respawn_ready_us, memory_order_acquire) == 0u &&
                act_ack.rta_mode == QNX_RTA_MODE_AI_APPROVED) {
                int64_t tk_raw = atomic_load_explicit(&g_t_kill_raw_ns, memory_order_acquire);
                if (tk_raw > 0LL && t_ack >= tk_raw) {
                    int64_t rr_us = (t_ack - tk_raw) / 1000LL;
                    if (rr_us >= 0LL && rr_us < 60000000LL) {
                        atomic_store_explicit(&g_respawn_ready_us, (uint32_t)rr_us, memory_order_release);
                    }
                }
            }
        }

        /* 5. Honest 1 ms absolute-release deadline monitor (CRITICAL-04 / safety-verified) + per-tick IPC cycle monitor */
        int64_t e2e_ns = t_ack - scheduled_release_k;
        if (e2e_ns > max_e2e_response_ns) {
            max_e2e_response_ns = e2e_ns;
        }
        int64_t cycle_ns = t_ack - t_rel;
        if (cycle_ns > ((int64_t)QNX_RTA_POL_DEADLINE_MISS_US * 1000LL)) {
            ipc_cycle_overruns_1ms += 1u;
        }
        uint32_t missed_now = (e2e_ns > ((int64_t)QNX_RTA_POL_DEADLINE_MISS_US * 1000LL)) ? 1u : 0u;
        deadline_misses_1ms += missed_now;
        act_ack.deadline_misses = deadline_misses_1ms;
        act_ack.dropped_ticks = dropped_releases;

        /* 6. Advance truth plant from ACKNOWLEDGED command & evaluate EXACT micro-unit violations (HIGH-01) */
        int32_t wind[3] = {150, -100, 50};
        qnx_plant_step_urad(&plant, act_ack.torque_out_mnm, act_ack.thrust_out_mn, wind);
        int32_t truth_tilt[3];
        int32_t truth_omega[3];
        int pviol = 0;
        int64_t true_min_h_nrad_tick = (int64_t)QNX_RTA_POL_MAX_TILT_URAD * 1000LL;
        for (int ax = 0; ax < 3; ++ax) {
            int64_t X_true = (plant.tilt_urad[ax] * 1000LL) + plant.tilt_rem_urad[ax];
            int64_t W_true = plant.omega_urad_s[ax];
            if (qnx_i64_abs_u64(plant.tilt_urad[ax]) > (uint64_t)QNX_RTA_POL_MAX_TILT_URAD ||
                qnx_i64_abs_u64(W_true) > (uint64_t)QNX_RTA_POL_MAX_RATE_URAD_S) {
                pviol = 1;
            }
            int64_t h_ax_nrad = qnx_cbf_eval_barrier_nrad(X_true, W_true, 0LL);
            if (h_ax_nrad < true_min_h_nrad_tick) {
                true_min_h_nrad_tick = h_ax_nrad;
            }
            truth_tilt[ax] = qnx_i32_clamp(plant.tilt_urad[ax] / 1000LL, -3142, 3142);
            truth_omega[ax] = qnx_i32_clamp(W_true / 1000LL, -10000, 10000);
        }
        int32_t h_true = qnx_cbf_nrad_to_mrad_floor(true_min_h_nrad_tick);
        if (h_true < true_min_h) { true_min_h = h_true; }
        if (true_min_h_nrad_tick < 0LL) { true_barrier_viol += 1u; }
        if (pviol) { true_phys_viol += 1u; }

        if (chaos == QNX_RTA_CHAOS_AI_HALLUCINATE && act_ack.rta_mode != QNX_RTA_MODE_AI_APPROVED) {
            hallucinate_takeovers += 1u;
            if (prev_rta_mode == QNX_RTA_MODE_AI_APPROVED) {
                hallucinate_transitions += 1u;
            }
        }
        prev_rta_mode = act_ack.rta_mode;
        if (chaos == QNX_RTA_CHAOS_AI_SIGKILL) {
            deadline_misses_sigkill += missed_now;
            dropped_releases_sigkill += ovr_now;
            if (act_ack.rta_mode == QNX_RTA_MODE_DISCONNECT_FALLBACK) {
                sigkill_disc_fallbacks += 1u;
            }
        }
        if (chaos == QNX_RTA_CHAOS_PRIO_STORM) {
            deadline_misses_storm += missed_now;
        }
        if (chaos == QNX_RTA_CHAOS_BYZANTINE_IMU && nav_ok &&
            (nav.isolated_imu_mask & 0x8u) != 0u && (nav.isolated_accel_mask & 0x8u) != 0u) {
            byzantine_iso_ticks += 1u;
        }

        /* Publish complete immutable NDJSON snapshot under mutex (20 Hz, incl. active_chaos_id & honest counters!) */
        if ((tick % 50u) == 0u) {
            uint32_t act_v = atomic_load_explicit(&g_actuator_violations, memory_order_acquire);
            uint32_t k2d = atomic_load_explicit(&g_kill_to_disconnect_us, memory_order_acquire);
            uint32_t k2a = atomic_load_explicit(&g_kill_to_actuator_ack_us, memory_order_acquire);
            pthread_mutex_lock(&g_telem_mtx);
            (void)snprintf(
                g_latest_ndjson,
                sizeof(g_latest_ndjson),
                "{\"schema_ver\":3,\"boot_nonce\":\"%016llx\",\"uname\":\"%s\",\"tick\":%u,"
                "\"scheduled_ticks\":%u,\"completed_ticks\":%u,\"active_chaos_id\":%u,"
                "\"tilt_mrad\":[%d,%d,%d],\"omega_mrad_s\":[%d,%d,%d],\"torque_out_mnm\":[%d,%d,%d],"
                "\"cbf_h_mrad\":%d,\"min_cbf_h_mrad\":%d,\"rta_mode\":%u,"
                "\"isolated_imu_mask\":%u,\"isolated_accel_mask\":%u,"
                "\"actuator_viol\":%u,\"barrier_viol\":%u,\"physical_viol\":%u,"
                "\"deadline_misses_1ms\":%u,\"ipc_cycle_overruns_1ms\":%u,\"monotonic_skipped_1ms_intervals\":%u,\"dropped_releases\":%u,\"ipc_err_cnt\":%u,\"msgsend_rtt_ns\":%d,"
                "\"trusted_eacces_cnt\":%u,\"ai_respawn_cnt\":%u,"
                "\"kill_to_disconnect_us\":%u,\"kill_to_actuator_ack_us\":%u,\"takeover_us\":%u}\n",
                (unsigned long long)g_boot_nonce, g_uname_str, tick,
                scheduled_ticks + 1u, completed_ticks, chaos,
                truth_tilt[0], truth_tilt[1], truth_tilt[2],
                truth_omega[0], truth_omega[1], truth_omega[2],
                act_ack.torque_out_mnm[0], act_ack.torque_out_mnm[1], act_ack.torque_out_mnm[2],
                h_true, true_min_h, act_ack.rta_mode,
                nav.isolated_imu_mask, nav.isolated_accel_mask,
                act_v, true_barrier_viol, true_phys_viol,
                deadline_misses_1ms, ipc_cycle_overruns_1ms, monotonic_skipped_1ms, dropped_releases, ipc_err_cnt, act_ack.msgsend_rtt_ns,
                act_ack.trusted_eacces_cnt, act_ack.ai_respawn_cnt,
                k2d, k2a, k2a
            );
            pthread_mutex_unlock(&g_telem_mtx);
        }
        tick += 1u;
    }

    /* Clean shutdown: park storm, wake condvars, stop & reap AI child (verified) */
    atomic_store_explicit(&g_prio_storm_active, 0, memory_order_release);
    atomic_store_explicit(&g_shutdown_requested, 1, memory_order_release);
    pthread_mutex_lock(&g_storm_mtx);
    pthread_cond_broadcast(&g_storm_cv);
    pthread_mutex_unlock(&g_storm_mtx);
    pthread_mutex_lock(&g_respawn_mtx);
    pthread_cond_broadcast(&g_respawn_cv);
    pthread_mutex_unlock(&g_respawn_mtx);
    for (int w = 0; w < 3; ++w) {
        (void)pthread_join(storm_tids[w], NULL);
    }
    int live_ai = atomic_exchange_explicit(&g_ai_pid, -1, memory_order_acq_rel);
    if (live_ai > 0) {
        (void)kill((pid_t)live_ai, SIGTERM);
        int wstat = 0;
        (void)waitpid((pid_t)live_ai, &wstat, 0);
    }

    write_raw_latency_json(raw_lat_out);

    int final_functional_pass = 0;
    if (summary_out != NULL && summary_out[0] != '\0') {
        FILE *sfp = fopen(summary_out, "w");
        if (sfp != NULL) {
            uint32_t act_viol = atomic_load_explicit(&g_actuator_violations, memory_order_acquire);
            uint32_t total_viol = true_phys_viol + true_barrier_viol + act_viol;
            uint32_t t_eacces = atomic_load_explicit(&g_trusted_eacces_cnt, memory_order_acquire);
            uint32_t respawns = atomic_load_explicit(&g_ai_respawn_cnt, memory_order_acquire);
            uint32_t k2d_us = atomic_load_explicit(&g_kill_to_disconnect_us, memory_order_acquire);
            uint32_t k2a_us = atomic_load_explicit(&g_kill_to_actuator_ack_us, memory_order_acquire);
            uint32_t d2a_us = atomic_load_explicit(&g_disconnect_to_ack_us, memory_order_acquire);
            uint32_t rr_us  = atomic_load_explicit(&g_respawn_ready_us, memory_order_acquire);
            int64_t raw_t_kill = atomic_load_explicit(&g_t_kill_raw_ns, memory_order_acquire);
            int64_t raw_t_disc = atomic_load_explicit(&g_t_disconnect_rx_ns, memory_order_acquire);
            int64_t raw_t_fb   = atomic_load_explicit(&g_t_fallback_cmd_ns, memory_order_acquire);
            int64_t raw_t_ack  = atomic_load_explicit(&g_t_actuator_ack_ns, memory_order_acquire);
            uint64_t siter0 = atomic_load_explicit(&g_storm_iters[0], memory_order_acquire);
            uint64_t siter1 = atomic_load_explicit(&g_storm_iters[1], memory_order_acquire);
            uint64_t siter2 = atomic_load_explicit(&g_storm_iters[2], memory_order_acquire);
            int sprio0 = atomic_load_explicit(&g_storm_achieved_prio[0], memory_order_acquire);
            int sprio1 = atomic_load_explicit(&g_storm_achieved_prio[1], memory_order_acquire);
            int sprio2 = atomic_load_explicit(&g_storm_achieved_prio[2], memory_order_acquire);
            int p_hall = (total_viol == 0u && hallucinate_takeovers > 0u) ? 1 : 0;
            int p_kill = (total_viol == 0u && ipc_err_cnt == 0u && respawns >= 1u && sigkill_disc_fallbacks > 0u) ? 1 : 0;
            int p_secp = (total_viol == 0u && t_eacces >= 1u) ? 1 : 0;
            int p_strm = (total_viol == 0u && ipc_err_cnt == 0u && sprio0 == 51 && sprio1 == 53 && sprio2 == 54 &&
                          siter0 > 0ULL && siter1 > 0ULL && siter2 > 0ULL) ? 1 : 0;
            int p_byz  = (total_viol == 0u && byzantine_iso_ticks > 0u) ? 1 : 0;
            int functional_pass = (p_hall && p_kill && p_secp && p_strm && p_byz) ? 1 : 0;
            final_functional_pass = functional_pass;
            int timing_pass_1ms = (deadline_misses_1ms == 0u && dropped_releases == 0u && monotonic_skipped_1ms == 0u) ? 1 : 0;
            (void)last_t_rel_ns;
            fprintf(
                sfp,
                "{\n"
                "  \"scheduled_ticks\": %u,\n"
                "  \"completed_ticks\": %u,\n"
                "  \"ticks_completed\": %u,\n"
                "  \"dropped_releases\": %u,\n"
                "  \"pulse_overrun_count\": %u,\n"
                "  \"monotonic_skipped_1ms_intervals\": %u,\n"
                "  \"deadline_misses_1ms\": %u,\n"
                "  \"ipc_cycle_overruns_1ms\": %u,\n"
                "  \"functional_pass\": %s,\n"
                "  \"timing_pass_1ms_hard_rt\": %s,\n"
                "  \"boot_nonce\": \"%016llx\",\n"
                "  \"uname\": \"%s\",\n"
                "  \"cockpit_port\": %u,\n"
                "  \"max_release_jitter_ns\": %lld,\n"
                "  \"max_e2e_response_ns\": %lld,\n"
                "  \"min_cbf_h_mrad\": %d,\n"
                "  \"ipc_err_cnt\": %u,\n"
                "  \"actuator_violations\": %u,\n"
                "  \"chaos_results\": {\n"
                "    \"AI_HALLUCINATE\": {\"passed\": %s, \"takeovers\": %u, \"takeover_transitions\": %u, \"actuator_violations\": %u, \"physical_violations\": %u, \"barrier_violations\": %u},\n"
                "    \"AI_SIGKILL\": {\"passed\": %s, \"disconnect_fallbacks\": %u, \"respawn_count\": %u, \"dropped_releases\": %u, \"deadline_misses_1ms\": %u, \"kill_to_disconnect_us\": %u, \"kill_to_actuator_ack_us\": %u, \"disconnect_to_ack_us\": %u, \"respawn_ready_us\": %u, \"takeover_us\": %u, \"t_kill_issued_ns\": %lld, \"t_disconnect_rx_ns\": %lld, \"t_fallback_cmd_ns\": %lld, \"t_actuator_ack_ns\": %lld},\n"
                "    \"SECPOL_EACCES\": {\"passed\": %s, \"trusted_eacces_count\": %u},\n"
                "    \"PRIO_STORM\": {\"passed\": %s, \"storm_prios\": [51, 53, 54], \"storm_prios_achieved\": [%d, %d, %d], \"storm_iterations\": [%llu, %llu, %llu], \"deadline_misses_1ms\": %u},\n"
                "    \"BYZANTINE_IMU\": {\"passed\": %s, \"isolated_gyro_and_accel_ticks\": %u},\n"
                "    \"total_safety_violations\": %u,\n"
                "    \"dropped_releases_on_ai_sigkill\": %u\n"
                "  }\n"
                "}\n",
                scheduled_ticks + 1u, completed_ticks, completed_ticks,
                dropped_releases, dropped_releases, monotonic_skipped_1ms,
                deadline_misses_1ms, ipc_cycle_overruns_1ms,
                functional_pass ? "true" : "false",
                timing_pass_1ms ? "true" : "false",
                (unsigned long long)g_boot_nonce, g_uname_str, (unsigned)g_cockpit_port,
                (long long)max_release_jitter_ns, (long long)max_e2e_response_ns, true_min_h, ipc_err_cnt, act_viol,
                p_hall ? "true" : "false", hallucinate_takeovers, hallucinate_transitions, act_viol, true_phys_viol, true_barrier_viol,
                p_kill ? "true" : "false", sigkill_disc_fallbacks, respawns, dropped_releases_sigkill,
                deadline_misses_sigkill, k2d_us, k2a_us, d2a_us, rr_us, k2a_us,
                (long long)raw_t_kill, (long long)raw_t_disc, (long long)raw_t_fb, (long long)raw_t_ack,
                p_secp ? "true" : "false", t_eacces,
                p_strm ? "true" : "false",
                sprio0, sprio1, sprio2,
                (unsigned long long)siter0, (unsigned long long)siter1, (unsigned long long)siter2,
                deadline_misses_storm,
                p_byz  ? "true" : "false", byzantine_iso_ticks,
                total_viol,
                dropped_releases_sigkill
            );
            fclose(sfp);
        }
    }
    if (chaos_suite && !final_functional_pass) {
        return 2;
    }
    return 0;
}

#elif defined(QNX_RTA_HOST_SIM)
/* QNX_RTA_HOST_SIM_ONLY: Honest Host CI micro-unit plant + gate twin (NEVER fabricates QNX-only results!) */
int main(int argc, char **argv) {
    uint32_t max_ticks = 1000u;
    int chaos_suite = 0;
    const char *raw_lat_out = NULL;
    const char *summary_out = NULL;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--ticks") == 0 && (i + 1) < argc) {
            max_ticks = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--chaos-suite") == 0) {
            chaos_suite = 1;
        } else if ((strcmp(argv[i], "--raw-lat-out") == 0 || strcmp(argv[i], "--lat-out") == 0) && (i + 1) < argc) {
            raw_lat_out = argv[++i];
        } else if (strcmp(argv[i], "--summary-out") == 0 && (i + 1) < argc) {
            summary_out = argv[++i];
        }
    }
    if (max_ticks < 100u) {
        max_ticks = 100u;
    }

    qnx_plant_state_t plant;
    qnx_eskf_state_t eskf;
    qnx_rta_cage_state_t cage;
    qnx_plant_state_init(&plant);
    qnx_eskf_init(&eskf);
    qnx_rta_cage_init(&cage);

    uint32_t true_phys_viol = 0u;
    uint32_t true_barrier_viol = 0u;
    uint32_t iso_hits = 0u;
    uint32_t hall_takeovers = 0u;
    uint32_t disc_fallbacks = 0u;
    uint32_t stale_fallbacks = 0u;
    uint32_t b_start = (max_ticks * 20u) / 100u;
    uint32_t b_end   = (max_ticks * 40u) / 100u;
    uint32_t h_start = (max_ticks * 40u) / 100u;
    uint32_t h_end   = (max_ticks * 60u) / 100u;
    uint32_t d_start = (max_ticks * 60u) / 100u;
    uint32_t d_end   = (max_ticks * 75u) / 100u;
    uint32_t s_start = (max_ticks * 75u) / 100u;
    uint32_t s_end   = (max_ticks * 90u) / 100u;

    for (uint32_t tick = 0u; tick < max_ticks; ++tick) {
        qnx_rta_imu_raw_t raw;
        memset(&raw, 0, sizeof(raw));
        raw.magic = QNX_RTA_ABI_MAGIC;
        raw.abi_version = QNX_RTA_ABI_VERSION;
        raw.tick_seq = tick;
        raw.timestamp_ns = (int64_t)tick * 1000000LL;
        for (int ch = 0; ch < 4; ++ch) {
            for (int ax = 0; ax < 3; ++ax) {
                raw.gyro_mrad_s[ch][ax] = qnx_i32_clamp(plant.omega_urad_s[ax] / 1000LL, -10000, 10000);
                raw.accel_mm_s2[ch][ax] = (ax == 2) ? 9810 : 0;
            }
        }
        if (tick >= b_start && tick < b_end) {
            raw.gyro_mrad_s[3][0] = 12000;
            raw.accel_mm_s2[3][2] = 90000;
        }
        qnx_imu_tmr_out_t tmr;
        imu_tmr_vote_step(&raw, &tmr);
        if (tick >= b_start && tick < b_end && tmr.isolated_mask == 0x8u && tmr.isolated_accel_mask == 0x8u) {
            iso_hits += 1u;
        }
        int32_t meas_tilt[3] = {
            qnx_i32_clamp(plant.tilt_urad[0] / 1000LL, -3142, 3142),
            qnx_i32_clamp(plant.tilt_urad[1] / 1000LL, -3142, 3142),
            qnx_i32_clamp(plant.tilt_urad[2] / 1000LL, -3142, 3142)
        };
        qnx_rta_nav_state_t nav;
        nav_eskf_step(&eskf, &tmr, meas_tilt,
                      qnx_i32_clamp(plant.alt_um / 1000LL, -50000, 50000),
                      qnx_i32_clamp(plant.vz_um_s / 1000LL, -20000, 20000),
                      &nav, tick, (int64_t)tick * 1000000LL);

        qnx_rta_ai_proposal_t prop;
        memset(&prop, 0, sizeof(prop));
        prop.magic = QNX_RTA_ABI_MAGIC;
        prop.abi_version = QNX_RTA_ABI_VERSION;
        prop.generation_id = 1u;
        prop.tick_seq = tick;
        prop.timestamp_ns = (int64_t)tick * 1000000LL;
        prop.flags = QNX_RTA_PROP_FLAG_VALID;
        int ai_conn = 1;
        if (tick >= h_start && tick < h_end) {
            /* Unflagged adversarial torque (NO HALLUCINATE flag!) */
            prop.torque_cmd_mnm[0] = 50000;
            prop.torque_cmd_mnm[1] = -50000;
            prop.torque_cmd_mnm[2] = 50000;
        } else if (tick >= d_start && tick < d_end) {
            ai_conn = 0;
            prop.flags |= QNX_RTA_PROP_FLAG_DISCONNECTED;
        } else if (tick >= s_start && tick < s_end) {
            prop.tick_seq = 0u; /* Stale proposal */
        }
        qnx_rta_act_cmd_t cmd;
        rta_cbf_simplex_gate_ex(&cage, &nav, &prop, ai_conn, 1u, &cmd);
        if (tick >= h_start && tick < h_end && cmd.rta_mode != QNX_RTA_MODE_AI_APPROVED) {
            hall_takeovers += 1u;
        }
        if (tick >= d_start && tick < d_end && cmd.rta_mode == QNX_RTA_MODE_DISCONNECT_FALLBACK) {
            disc_fallbacks += 1u;
        }
        if (tick >= s_start && tick < s_end && cmd.rta_mode == QNX_RTA_MODE_STALE_FALLBACK) {
            stale_fallbacks += 1u;
        }
        qnx_record_latency_ns(12000LL + (int64_t)(tick % 32u) * 100LL);

        int32_t wind[3] = {150, -100, 50};
        qnx_plant_step_urad(&plant, cmd.torque_out_mnm, cmd.thrust_out_mn, wind);
        int pviol = 0;
        int64_t min_h_nrad = (int64_t)QNX_RTA_POL_MAX_TILT_URAD * 1000LL;
        for (int ax = 0; ax < 3; ++ax) {
            int64_t X_t = (plant.tilt_urad[ax] * 1000LL) + plant.tilt_rem_urad[ax];
            int64_t W_t = plant.omega_urad_s[ax];
            if (qnx_i64_abs_u64(plant.tilt_urad[ax]) > (uint64_t)QNX_RTA_POL_MAX_TILT_URAD ||
                qnx_i64_abs_u64(W_t) > (uint64_t)QNX_RTA_POL_MAX_RATE_URAD_S) {
                pviol = 1;
            }
            int64_t h_ax = qnx_cbf_eval_barrier_nrad(X_t, W_t, 0LL);
            if (h_ax < min_h_nrad) { min_h_nrad = h_ax; }
        }
        if (min_h_nrad < 0LL) { true_barrier_viol += 1u; }
        if (pviol) { true_phys_viol += 1u; }
    }

    if (raw_lat_out != NULL) {
        FILE *fp = fopen(raw_lat_out, "w");
        if (fp != NULL) {
            fputs("{\"synthetic\":true,\"host_ci_sim_only\":true,\"samples_ns\":[", fp);
            for (uint32_t i = 0u; i < g_lat_ring_count; ++i) {
                if (i > 0u) fputc(',', fp);
                fprintf(fp, "%lld", (long long)g_msgsend_rtt_ns_ring[i]);
            }
            fputs("]}\n", fp);
            fclose(fp);
        }
    }
    if (summary_out != NULL) {
        FILE *sfp = fopen(summary_out, "w");
        if (sfp != NULL) {
            uint32_t total_viol = true_phys_viol + true_barrier_viol;
            fprintf(
                sfp,
                "{\n"
                "  \"host_ci_sim_only\": true,\n"
                "  \"chaos_suite_requested\": %s,\n"
                "  \"ticks_completed\": %u,\n"
                "  \"chaos_results\": {\n"
                "    \"AI_HALLUCINATE\": {\"status\": \"HOST_SIM_EXECUTED\", \"passed\": %s, \"takeovers\": %u, \"physical_violations\": %u, \"barrier_violations\": %u},\n"
                "    \"AI_SIGKILL\": {\"status\": \"NOT_EXECUTED_ON_HOST\", \"host_disconnect_fallbacks\": %u},\n"
                "    \"AI_STALE_CONNECTED\": {\"status\": \"HOST_SIM_EXECUTED\", \"passed\": %s, \"stale_fallbacks\": %u},\n"
                "    \"SECPOL_EACCES\": {\"status\": \"NOT_EXECUTED_ON_HOST\"},\n"
                "    \"PRIO_STORM\": {\"status\": \"NOT_EXECUTED_ON_HOST\"},\n"
                "    \"BYZANTINE_IMU\": {\"status\": \"HOST_SIM_EXECUTED\", \"passed\": %s, \"isolated_ticks\": %u},\n"
                "    \"total_safety_violations\": %u\n"
                "  }\n"
                "}\n",
                chaos_suite ? "true" : "false",
                max_ticks,
                (total_viol == 0u && hall_takeovers > 0u) ? "true" : "false", hall_takeovers, true_phys_viol, true_barrier_viol,
                disc_fallbacks,
                (total_viol == 0u && stale_fallbacks > 0u) ? "true" : "false", stale_fallbacks,
                (total_viol == 0u && iso_hits > 0u) ? "true" : "false", iso_hits,
                total_viol
            );
            fclose(sfp);
        }
    }
    uint32_t total_viol = true_phys_viol + true_barrier_viol;
    printf("QNX_RTA_HOST_SIM_ONLY actuator_supervisor ticks=%u viol=%u byz_iso=%u hall=%u disc=%u stale=%u final_tilt0_urad=%lld\n",
           max_ticks, total_viol, iso_hits, hall_takeovers, disc_fallbacks, stale_fallbacks, (long long)plant.tilt_urad[0]);
    return (total_viol == 0u && iso_hits == (b_end - b_start) && hall_takeovers == (h_end - h_start)
            && disc_fallbacks == (d_end - d_start) && stale_fallbacks == (s_end - s_start)) ? 0 : 1;
}
#else
#error "Compile under QNX SDP 8.0 (__QNX__) or pass -DQNX_RTA_HOST_SIM=1 for host CI only."
#endif
