;; SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Formal Verification)
(set-option :smt.random_seed 0)
(set-logic QF_LRA)

; Fast exact QF_LRA reduction for SCAR-GNC-F72 / H08 quaternion renormalization norm closure
; Given n = floor(sqrt(N)) >= S/2 (S = 2^30 = 1073741824, B = 8):
;   1 <= r^2 <= 1 + 4/S,  0 <= d^2 <= 1,  -2 <= u^T d <= 2
; Exact quantized squared norm: norm2 = S^2 * r^2 + 2*S*(u^T d) + d^2
(declare-const r2 Real)
(declare-const d2 Real)
(declare-const ud Real)
(declare-const norm2 Real)
(assert (and (>= r2 1.0) (<= (* 1073741824.0 r2) 1073741828.0)))
(assert (and (>= d2 0.0) (<= d2 1.0)))
(assert (and (>= ud (- 2.0)) (<= ud 2.0)))
(assert (= norm2 (+ (* 1152921504606846976.0 r2) (* 2147483648.0 ud) d2)))
; Negation: norm2 escapes [(S - B)^2, (S + B)^2]
(assert (or (< norm2 1152921487426977856.0)
            (> norm2 1152921521786716224.0)))
(check-sat)
