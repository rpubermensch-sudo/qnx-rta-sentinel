;; SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Formal Verification)
(set-option :smt.random_seed 0)
(set-logic QF_LIA)
; PLANTED MUTATION: Overload C_imu = 700 us in exact Joseph-Pandya recurrence -> MUST return sat!

; Symbolic Joseph-Pandya Exact Fixed-Point RTA with Jitter J_j & Blocking B_i (C06: ZERO hardcoded WCRT!)
; R_i = C_i + B_i + sum_{j in hp(i)} ceil((R_i + J_j) / T_j) * C_j
(declare-const R_sup Int) (declare-const R_gate Int) (declare-const R_act Int)
(declare-const R_nav Int) (declare-const R_imu Int)
; Exact integer ceiling multipliers k_ij satisfying (k_ij - 1)*T_j < R_i + J_j <= k_ij*T_j
(declare-const k_gs Int)
(declare-const k_as Int) (declare-const k_ag Int)
(declare-const k_ns Int) (declare-const k_ng Int) (declare-const k_na Int)
(declare-const k_is Int) (declare-const k_ig Int) (declare-const k_ia Int) (declare-const k_in Int)

(define-fun is_ceil ((k Int) (num Int) (den Int)) Bool
  (and (>= k 1) (< (* (- k 1) den) num) (<= num (* k den))))

(assert (= R_sup (+ 50 10)))

(assert (is_ceil k_gs (+ R_gate 5) 1000))
(assert (= R_gate (+ 80 10 (* k_gs 50))))

(assert (is_ceil k_as (+ R_act 5) 1000))
(assert (is_ceil k_ag (+ R_act 5) 1000))
(assert (= R_act (+ 70 10
                    (* k_as 50) (* k_ag 80))))

(assert (is_ceil k_ns (+ R_nav 5) 1000))
(assert (is_ceil k_ng (+ R_nav 5) 1000))
(assert (is_ceil k_na (+ R_nav 5) 1000))
(assert (= R_nav (+ 180 10
                    (* k_ns 50) (* k_ng 80) (* k_na 70))))

(assert (is_ceil k_is (+ R_imu 5) 1000))
(assert (is_ceil k_ig (+ R_imu 5) 1000))
(assert (is_ceil k_ia (+ R_imu 5) 1000))
(assert (is_ceil k_in (+ R_imu 5) 1000))
(assert (= R_imu (+ 700 10
                    (* k_is 50) (* k_ig 80)
                    (* k_ia 70) (* k_in 180))))
; Restrict to least fixed point (minimal positive solution <= deadline * 2)
(assert (<= R_gate 2000))
(assert (<= R_act 2000))
(assert (<= R_nav 2000))
(assert (<= R_imu 2000))
; Negation: any hard-RT process misses 1000 us deadline OR margin < 40%
(assert (or (> R_sup 1000) (> R_gate 1000) (> R_act 1000)
            (> R_nav 1000) (> R_imu 1000)
            (< (* (- 1000 R_imu) 100) (* 40 1000))))
(check-sat)
