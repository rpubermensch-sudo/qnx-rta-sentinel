#!/usr/bin/env bash
# Standalone One-Command Z3 + CBMC DFCC Reproducer (works in private repo AND public clean-room export!)
set -euo pipefail

FORMAL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${FORMAL_DIR}/.." && pwd)"

if [[ -f "${ROOT_DIR}/src/qnx_rta_math.h" ]]; then
  INC_DIR="${ROOT_DIR}/src"
elif [[ -f "${ROOT_DIR}/qnx_c11/qnx_rta_math.h" ]]; then
  INC_DIR="${ROOT_DIR}/qnx_c11"
else
  echo "ERROR: Cannot locate qnx_rta_math.h in ${ROOT_DIR}/src or ${ROOT_DIR}/qnx_c11" >&2
  exit 1
fi

echo "=== [1/3] Z3 Formal Proofs (6 UNSAT + 3 SAT Mutation Traps) ==="
z3 --version
for f in "${FORMAL_DIR}"/z3_0*.smt2; do
  res="$(z3 -T:10 "$f" | head -n 1)"
  echo "$(basename "$f"): ${res}"
  [[ "${res}" == "unsat" ]] || { echo "FAIL: expected unsat for $f" >&2; exit 2; }
done
for f in "${FORMAL_DIR}"/z3_trap_*.smt2; do
  res="$(z3 -T:10 "$f" | head -n 1)"
  echo "$(basename "$f") (trap): ${res}"
  [[ "${res}" == "sat" ]] || { echo "FAIL: expected sat for trap $f" >&2; exit 3; }
done

echo "=== [2/4] CBMC Direct Harnesses (--drop-unused-functions --unwinding-assertions) ==="
cbmc --version
CBMC_FLAGS=(
  -I "${INC_DIR}"
  --drop-unused-functions
  --unwind 34
  --unwinding-assertions
  --bounds-check
  --pointer-check
  --signed-overflow-check
  --unsigned-overflow-check
  --div-by-zero-check
  --conversion-check
)
for fn in harness_tmr_vote harness_cbf_plant_step harness_ai_int8_bounds; do
  echo "--- CBMC ${fn} ---"
  cbmc "${FORMAL_DIR}/qnx_rta_cbmc_harness.c" --function "${fn}" "${CBMC_FLAGS[@]}"
done

echo "=== [3/4] CBMC DFCC Outer Gate + Both Helper Contract Enforcements + ESKF ==="
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "${TMP_DIR}"' EXIT
CBMC_DFCC_FLAGS=(
  --object-bits 10
  --drop-unused-functions
  --unwind 34
  --unwinding-assertions
  --bounds-check
  --pointer-check
  --signed-overflow-check
  --unsigned-overflow-check
  --div-by-zero-check
  --conversion-check
)

echo "--- CBMC DFCC --enforce-contract qnx_cbf_eval_barrier_nrad ---"
goto-cc -DDFCC_ENTRY_CBF_EVAL -I "${INC_DIR}" "${FORMAL_DIR}/qnx_rta_cbmc_gate_dfcc.c" -o "${TMP_DIR}/cbf_eval.gb"
goto-instrument --dfcc main \
  --enforce-contract qnx_cbf_eval_barrier_nrad \
  "${TMP_DIR}/cbf_eval.gb" "${TMP_DIR}/cbf_eval_enf.gb"
cbmc "${TMP_DIR}/cbf_eval_enf.gb" "${CBMC_DFCC_FLAGS[@]}"

echo "--- CBMC DFCC --enforce-contract qnx_cbf_urad_successor_safe ---"
goto-cc -DDFCC_ENTRY_CBF_SUCC -I "${INC_DIR}" "${FORMAL_DIR}/qnx_rta_cbmc_gate_dfcc.c" -o "${TMP_DIR}/cbf_succ.gb"
goto-instrument --dfcc main \
  --enforce-contract qnx_cbf_urad_successor_safe \
  "${TMP_DIR}/cbf_succ.gb" "${TMP_DIR}/cbf_succ_enf.gb"
cbmc "${TMP_DIR}/cbf_succ_enf.gb" "${CBMC_DFCC_FLAGS[@]}"

echo "--- CBMC DFCC --enforce-contract qnx_cbf_compute_emergency_torque ---"
goto-cc -DDFCC_ENTRY_CBF_EMG -I "${INC_DIR}" "${FORMAL_DIR}/qnx_rta_cbmc_gate_dfcc.c" -o "${TMP_DIR}/cbf_emg.gb"
goto-instrument --dfcc main \
  --enforce-contract qnx_cbf_compute_emergency_torque \
  --replace-call-with-contract qnx_cbf_urad_successor_safe \
  "${TMP_DIR}/cbf_emg.gb" "${TMP_DIR}/cbf_emg_enf.gb"
cbmc "${TMP_DIR}/cbf_emg_enf.gb" "${CBMC_DFCC_FLAGS[@]}"

echo "--- CBMC DFCC harness_notch_cbf_gate (all 5 modes + notch + plant, replacing 3 enforced CBF contracts) ---"
goto-cc -I "${INC_DIR}" "${FORMAL_DIR}/qnx_rta_cbmc_gate_dfcc.c" -o "${TMP_DIR}/gate.gb"
goto-instrument --dfcc main \
  --replace-call-with-contract qnx_cbf_eval_barrier_nrad \
  --replace-call-with-contract qnx_cbf_urad_successor_safe \
  --replace-call-with-contract qnx_cbf_compute_emergency_torque \
  "${TMP_DIR}/gate.gb" "${TMP_DIR}/gate_dfcc.gb"
cbmc "${TMP_DIR}/gate_dfcc.gb" "${CBMC_DFCC_FLAGS[@]}"

echo "--- CBMC DFCC --enforce-contract qnx_isqrt64 ---"
goto-cc -DDFCC_ENTRY_ISQRT -I "${INC_DIR}" "${FORMAL_DIR}/qnx_rta_cbmc_eskf_dfcc.c" -o "${TMP_DIR}/isqrt.gb"
goto-instrument --dfcc main \
  --enforce-contract qnx_isqrt64 \
  "${TMP_DIR}/isqrt.gb" "${TMP_DIR}/isqrt_enf.gb"
cbmc "${TMP_DIR}/isqrt_enf.gb" "${CBMC_DFCC_FLAGS[@]}"

echo "--- CBMC DFCC --enforce-contract qnx_quat_renorm_q30 ---"
goto-cc -DDFCC_ENTRY_QUAT -I "${INC_DIR}" "${FORMAL_DIR}/qnx_rta_cbmc_eskf_dfcc.c" -o "${TMP_DIR}/quat.gb"
goto-instrument --dfcc main \
  --enforce-contract qnx_quat_renorm_q30 \
  --replace-call-with-contract qnx_isqrt64 \
  "${TMP_DIR}/quat.gb" "${TMP_DIR}/quat_enf.gb"
cbmc "${TMP_DIR}/quat_enf.gb" "${CBMC_DFCC_FLAGS[@]}"

echo "--- CBMC DFCC harness_eskf_step (replacing BOTH enforced helper contracts) ---"
goto-cc -I "${INC_DIR}" "${FORMAL_DIR}/qnx_rta_cbmc_eskf_dfcc.c" -o "${TMP_DIR}/eskf.gb"
goto-instrument --dfcc main \
  --replace-call-with-contract qnx_quat_renorm_q30 \
  --replace-call-with-contract qnx_isqrt64 \
  "${TMP_DIR}/eskf.gb" "${TMP_DIR}/eskf_dfcc.gb"
cbmc "${TMP_DIR}/eskf_dfcc.gb" "${CBMC_DFCC_FLAGS[@]}"

echo "=== [4/4] Planted Overflow Trap (MUST return VERIFICATION FAILED, exit 10) ==="
set +e
cbmc "${FORMAL_DIR}/qnx_rta_cbmc_harness.c" --function harness_trap_overflow_unclamped "${CBMC_FLAGS[@]}"
TRAP_RC=$?
set -e
[[ "${TRAP_RC}" -eq 10 ]] || { echo "FAIL: planted overflow trap returned rc=${TRAP_RC}, expected 10" >&2; exit 4; }
echo "ALL_PROOFS_AND_TRAPS_VERIFIED_OK"
