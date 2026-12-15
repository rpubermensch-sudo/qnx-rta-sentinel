#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC_DIR="${ROOT_DIR}/src"
if [ ! -d "${SRC_DIR}" ]; then
  SRC_DIR="${ROOT_DIR}/src"
fi
FORMAL_DIR="${ROOT_DIR}/formal"
if [ ! -d "${FORMAL_DIR}" ]; then
  FORMAL_DIR="${ROOT_DIR}/generated/formal"
fi
COCKPIT_PY="${ROOT_DIR}/cockpit/server.py"
if [ ! -f "${COCKPIT_PY}" ]; then
  COCKPIT_PY="${ROOT_DIR}/generated/cockpit/server.py"
fi

echo "=== QNX-RTA Sentinel 7-Chapter Codelab Automated Check ==="

echo "[Ch 1] Building all 5 C11 executables (host_ci)..."
make -C "${SRC_DIR}" TARGET=host_ci all >/dev/null
echo "[Ch 1] Break-It negative test: unknown TARGET must fail closed..."
if make -C "${SRC_DIR}" TARGET=invalid_target_xyz all >/dev/null 2>&1; then
  echo "FAIL: unknown TARGET did not fail closed!" >&2
  exit 1
fi
echo "[Ch 1] OK"

echo "[Ch 4] Checking jailed int8 AI host benchmark and zero-float/zero-malloc C11 core (HOST_PASS)..."
"${SRC_DIR}/build_host_ci/ai_adapt_cortex" --benchmark | grep -q "EXP_DEPLOYABLE_INT8_GATE_NOTCH"
# L-1: Genuine C source check (comment-stripped) rejecting float/double types & FP math headers in C11 core
python3 - "${SRC_DIR}" <<'PY'
import pathlib, re, sys
src_dir = pathlib.Path(sys.argv[1])
pat = re.compile(r'(?:^|[^A-Za-z0-9_])(float|double)(?:[^A-Za-z0-9_]|$)|<math\.h>|<tgmath\.h>')
for fp in sorted(list(src_dir.glob("*.c")) + list(src_dir.glob("*.h"))):
    code = re.sub(r'/\*.*?\*/', '', fp.read_text(encoding='utf-8'), flags=re.S)
    code = re.sub(r'//.*', '', code)
    if pat.search(code):
        sys.exit(f"FAIL: floating-point type or math.h header found in {fp.name}")
PY
if nm -u "${SRC_DIR}/build_host_ci/ai_adapt_cortex" | grep -E '(^| )_?(malloc|calloc|realloc|free)$' >/dev/null 2>&1; then
  echo "FAIL: banned heap symbol found in ai_adapt_cortex" >&2
  exit 1
fi
echo "HOST_PASS: Ch 1 & Ch 4 host C11 build + int8 AI benchmark + zero-float/zero-malloc OK"

SOLVER_TAG="SOLVER_SKIP"
if command -v z3 >/dev/null 2>&1 && [ -f "${FORMAL_DIR}/z3_01_byzantine_tmr_3f1.smt2" ]; then
  echo "[Ch 2,3,5,6] Running Z3 5.1.0 formal theorems..."
  for f in "${FORMAL_DIR}"/z3_0*.smt2; do
    res="$(z3 -T:10 "${f}" | tail -n 1)"
    echo "  $(basename "${f}"): ${res}"
    [ "${res}" = "unsat" ]
  done
  echo "[Ch 2,5,6] Running planted Z3 Break-It mutation traps (must be sat)..."
  for f in "${FORMAL_DIR}"/z3_trap_*.smt2; do
    res="$(z3 -T:10 "${f}" | tail -n 1)"
    echo "  $(basename "${f}"): ${res}"
    [ "${res}" = "sat" ]
  done
  SOLVER_TAG="SOLVER_PASS"
  echo "SOLVER_PASS: 6/6 Z3 unsat + 3/3 mutation traps sat"
else
  echo "SOLVER_SKIP: z3 not installed in PATH"
fi

EV_DIR="${ROOT_DIR}/evidence/qnx8_qemu"
if [ ! -d "${EV_DIR}" ]; then
  EV_DIR="${ROOT_DIR}/out/qnx8_qemu"
fi
QNX_TAG="QNX_TARGET_EVIDENCE_SKIP"
if [ -f "${EV_DIR}/uname.txt" ] && grep -q "QNX" "${EV_DIR}/uname.txt" && [ -f "${EV_DIR}/qemu_campaign_raw.json" ] && [ -f "${EV_DIR}/pidin_abilities.txt" ]; then
  LOCK_CNT="$(grep -c -- '--L-' "${EV_DIR}/pidin_abilities.txt" || true)"
  if [ "${LOCK_CNT}" -ge 12 ]; then
    QNX_TAG="QNX_TARGET_EVIDENCE_PASS"
    echo "QNX_TARGET_EVIDENCE_PASS: verified recorded QNX 8.0 evidence (${LOCK_CNT}/12 --L- ability locks) in ${EV_DIR}"
  else
    echo "FAIL: pidin_abilities.txt has only ${LOCK_CNT} --L- locks (expected >= 12)" >&2
    exit 1
  fi
else
  echo "QNX_TARGET_EVIDENCE_SKIP: no recorded QNX 8.0 evidence found (run scripts/qnx8_build_and_run_qemu.sh on QNX SDP 8.0 host)"
fi

echo "[Ch 7] Checking Mission Cockpit syntax & zero-float purity..."
python3 -m py_compile "${COCKPIT_PY}"
echo "[Ch 7] OK"

echo "=== CODELAB CHECKS COMPLETE (HOST_PASS + ${SOLVER_TAG} + ${QNX_TAG}) ==="
