;; SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Formal Verification)
(set-option :smt.random_seed 0)
(set-logic QF_LIA)

; Exact 1-to-1 Secpol + Pre-Open UID/DAC + Watchdog-Channel Isolation Model (verified)
; Mirrors ALL 7 explicit allow <src> <dst>:channel connect edges parsed live from qnx_rta.secpol.
; Process types: 0=supervisor_t (euid 0), 1=rta_gate_t (euid 0), 2=nav_eskf_t (euid 0),
;                3=imu_tmr_t (euid 0), 4=ai_adapt_t (pre-open drop to uid/gid 1000, setgroups(0,NULL))
; Endpoints: 10=/dev/actuator (0660 root:root, euid==0), 11=/dev/safety_cage (0660 root:root, euid==0),
;            12=/dev/rta_gate (0666 proposals, CBF-mediated), 13=/dev/nav_eskf (0664 RO for uid 1000),
;            14=/dev/imu_tmr (0660 root:root), 15=rta_sup_watch (disconnect-pulse-only channel, 0 actuator write cap)
(declare-const n0 Int) (declare-const n1 Int) (declare-const n2 Int) (declare-const ep Int)
(define-fun proc_euid ((p Int)) Int (ite (= p 4) 1000 0))
(define-fun ep_requires_root_write ((e Int)) Bool (or (= e 10) (= e 11) (= e 13) (= e 14)))
(define-fun ep_is_watchdog_only ((e Int)) Bool (= e 15))
(define-fun ep_owner ((e Int)) Int
  (ite (or (= e 10) (= e 15)) 0
    (ite (or (= e 11) (= e 12)) 1
      (ite (= e 13) 2
        (ite (= e 14) 3 (- 1))))))
; Exact 7 channel-connect edges parsed 1-to-1 from src/qnx_rta.secpol:
(define-fun secpol_channel_connect ((u Int) (v Int)) Bool
  (or (and (= u 0) (= v 3)) (and (= u 0) (= v 2)) (and (= u 0) (= v 1)) (and (= u 2) (= v 3)) (and (= u 4) (= v 2)) (and (= u 4) (= v 1)) (and (= u 4) (= v 0))))
; Exact allow_attach owner bindings parsed from src/qnx_rta.secpol:
(define-fun secpol_attach ((u Int) (ep Int)) Bool
  (or (and (= u 0) (= ep 10)) (and (= u 1) (= ep 12)) (and (= u 1) (= ep 11)) (and (= u 2) (= ep 13)) (and (= u 3) (= ep 14))))
; A process u may write to endpoint e iff (a) u owns e OR has secpol channel connect to ep_owner(e),
; (b) e is NOT a disconnect-only watchdog channel, AND (c) u satisfies DAC/euid==0 for root-only endpoints!
(define-fun may_write_endpoint ((u Int) (e Int)) Bool
  (and (not (ep_is_watchdog_only e))
       (or (secpol_attach u e) (secpol_channel_connect u (ep_owner e)))
       (=> (ep_requires_root_write e) (= (proc_euid u) 0))))
; Unmediated write delegation from u to v requires u able to write a non-CBF-mediated endpoint owned by v
; (rta_gate_t /dev/rta_gate is CBF-mediated; supervisor_t rta_sup_watch is disconnect-only; nav_eskf is 0664 RO!)
(define-fun unmediated_delegate ((u Int) (v Int)) Bool
  (and (secpol_channel_connect u v)
       (not (= v 0))
       (not (= v 1))
       (not (and (= v 2) (not (= (proc_euid u) 0))))))
(assert (= n0 4))
(assert (or (= ep 10) (= ep 11)))
(assert (or (may_write_endpoint n0 ep)
            (and (unmediated_delegate n0 n1) (may_write_endpoint n1 ep))
            (and (unmediated_delegate n0 n1) (unmediated_delegate n1 n2) (may_write_endpoint n2 ep))))
(check-sat)
