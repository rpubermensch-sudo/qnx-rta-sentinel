# QNX-RTA Sentinel — 30-Minute Interactive "Break-It" QNX 8.0 Codelab

> **Total Duration:** 30 minutes across 7 hands-on chapters.
> **Architecture:** 5 isolated QNX Neutrino 8.0 processes (`actuator_supervisor` prio 63/52/18, `rta_gate_resmgr` 55f fixed via `_NTO_CHF_FIXED_PRIORITY`, `nav_eskf_resmgr` 50f base -> 63f/20f via QNX PI, `imu_tmr_resmgr` 48f base -> 63f via QNX PI, `ai_adapt_cortex` 20f) communicating via checked `MsgSendvs`/`MsgReceive`/`MsgReply`, `procmgr_ability()` (12 real QNX 8.0 abilities denied with `PROCMGR_AOP_LOCK`), `setgroups(0, NULL)`, and default-deny `secpol`.
> **Automated Check:** Run `bash codelab/check.sh` at any point to verify all 7 chapters.

## Chapter 1: Build & 5-Process QNX 8.0 Microkernel Topology (4 min)

**Prerequisites:** QNX SDP 8.0 (`source ~/qnx800/qnxsdp-env.sh`) or host `clang` + `make`.

```bash
make -C src TARGET=qnx_aarch64 all
# Or fast host CI build:
make -C src TARGET=host_ci all
```

**Expected Output:** Builds all 5 isolated executables (`imu_tmr_resmgr`, `nav_eskf_resmgr`, `rta_gate_resmgr`, `actuator_supervisor`, `ai_adapt_cortex`) with `-std=c11 -O2 -Wall -Wextra -Werror` and 0 warnings.

**Break It & Watch It Fail:** Pass an invalid target (`make -C src TARGET=invalid_target all`) and watch the Makefile fail closed immediately instead of silently falling back to a host build.

## Chapter 2: Byzantine 3f+1 IMU TMR Voting & NIS Isolation (4 min)

**Prerequisites:** Z3 5.1.0 installed (`z3 --version`).

```bash
z3 -T:10 formal/z3_01_byzantine_tmr_3f1.smt2
z3 -T:10 formal/z3_trap_01_byzantine_2faults.smt2
```

**Expected Output:** `z3_01_byzantine_tmr_3f1.smt2` outputs `unsat` (trimmed-median output stays inside `[min_honest, max_honest]` for `f=1`); `z3_trap_01_byzantine_2faults.smt2` outputs `sat`.

**Break It & Watch It Fail:** Spoof 2 of 4 IMUs simultaneously (`f=2 > (4-1)/3`) in `z3_trap_01_byzantine_2faults.smt2` and watch Z3 produce a concrete counterexample (`sat`) proving 4 replicas cannot tolerate 2 Byzantine faults.

## Chapter 3: Zero-Float Q2.30 ESKF & CBMC DFCC Quaternion Norm Closure (4 min)

**Prerequisites:** Z3 5.1.0 + CBMC 6.11.0 (`cbmc --version`).

```bash
z3 -T:10 formal/z3_02_q30_norm_truncation.smt2
bash formal/run_proofs.sh
```

**Expected Output:** `z3_02_q30_norm_truncation.smt2` proves `unsat` in <0.2s; CBMC DFCC (`--drop-unused-functions --unwinding-assertions`) verifies `harness_eskf_step` with 0 failed properties.

**Break It & Watch It Fail:** Remove the `S/2` (`2^29`) quaternion renormalization floor or run `harness_trap_overflow_unclamped` and watch CBMC fail closed with `VERIFICATION FAILED`.

## Chapter 4: Jailed <128 KB int8 AI, setgroups + procmgr_ability & secpol (5 min)

**Prerequisites:** Host CI build completed (`src/build_host_ci/ai_adapt_cortex`).

```bash
./src/build_host_ci/ai_adapt_cortex --benchmark
./src/build_host_ci/ai_adapt_cortex --chaos-probe-actuator
nm -u src/build_host_ci/ai_adapt_cortex | grep -E 'malloc|free|adddf|muldf' || echo ZERO_MALLOC_ZERO_FLOAT_OK
```

**Expected Output:** `weights_bytes: 1808`, deployable `EXP_DEPLOYABLE_INT8_GATE_NOTCH` (`4.38 mrad` att RMS vs `41.86 mrad` Static PD, tracking within `~1.4x` of hand-tuned PD+observer `3.12 mrad` across all 5 held-out disturbance profiles on the shared production plant), `ZERO_MALLOC_ZERO_FLOAT_OK`.

**Break It & Watch It Fail:** Omit `setgroups(0, NULL)` / `setuid(1000)` before opening devices on QNX 8.0 -> `open("/dev/actuator")` (`0660 root:root`) succeeds instead of returning `EACCES` (errno 13)!

## Chapter 5: Inductive Post-Notch CBF Safety Cage & Freshness Gate (5 min)

**Prerequisites:** Z3 5.1.0 (`formal/z3_03_cbf_invariance_cage.smt2`, `formal/z3_04_notch_schur_cohn_stability.smt2`).

```bash
z3 -T:10 formal/z3_03_cbf_invariance_cage.smt2
z3 -T:10 formal/z3_04_notch_schur_cohn_stability.smt2
z3 -T:10 formal/z3_trap_02_cbf_guard_deleted.smt2
```

**Expected Output:** `z3_03` and `z3_04` (honest `-0.0384 ppm` DC gain `26,031,859/26,031,860`) return `unsat`; `z3_trap_02` returns `sat`.

**Break It & Watch It Fail:** Delete the speculative post-notch CBF guard (`z3_trap_02_cbf_guard_deleted.smt2`) or bypass `tick_seq` freshness gating -> Z3 flips `sat` and stale/unsafe torque slips past the notch filter!

## Chapter 6: MsgSendvs IPC, _PULSE_CODE_DISCONNECT & PRIO_STORM (51,53,54) (4 min)

**Prerequisites:** Z3 5.1.0 (`formal/z3_05_msgsend_wcet_deadlock.smt2`, `formal/z3_06_secpol_noninterference.smt2`).

```bash
z3 -T:10 formal/z3_05_msgsend_wcet_deadlock.smt2
z3 -T:10 formal/z3_06_secpol_noninterference.smt2
z3 -T:10 formal/z3_trap_03_wcrt_overload.smt2
```

**Expected Output:** Joseph-Pandya symbolic WCRT proves `unsat` (`490 us <= 1000 us`), `secpol` non-interference proves `unsat`, and `z3_trap_03_wcrt_overload.smt2` returns `sat`.

**Break It & Watch It Fail:** Drop `PRIO_STORM` threads below prio `48` (no priority inversion exercised!) or overload `C_imu` in `z3_trap_03_wcrt_overload.smt2` -> Joseph-Pandya recurrence immediately proves deadline violation (`sat`)!

## Chapter 7: Live Mission Cockpit, POST Chaos & Disconnect-Freeze Verification (4 min)

**Prerequisites:** Python 3.10+ (`python3 --version`).

```bash
python3 cockpit/server.py --host 127.0.0.1 --port 8780 &
curl -sf http://127.0.0.1:8780/api/proofs | head -c 300
curl -sf -X POST http://127.0.0.1:8780/api/chaos/ai_hallucinate
```

**Expected Output:** `/api/proofs` computes live disk SHA-256 digests (`manifest_source: LIVE_DISK_COMPUTED_SHA256`), `POST /api/chaos/ai_hallucinate` triggers `CBF_CLAMPED`, `GET /api/chaos/ai_hallucinate` returns `405`.

**Break It & Watch It Fail:** Kill the QNX 8.0 QEMU TCP telemetry bridge while in `LIVE_QNX8_QEMU` mode -> within `1500 ms` the Cockpit freezes all telemetry and displays the red `STALE / QNX DISCONNECTED` banner instead of faking live numbers!
