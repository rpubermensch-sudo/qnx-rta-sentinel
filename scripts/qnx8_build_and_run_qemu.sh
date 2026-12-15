#!/usr/bin/env bash
# QNX SDP 8.0 Live Cross-Compile (Colima Rosetta linux/amd64) & Native macOS QEMU Runner.
# Strict anti-theater: exits with code 2 (AWAITING_QNX800_SDK) if QNX SDP 8.0 is absent.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SDK_ROOT="${1:-${QNX_SDP_ROOT:-}}"
OUT_DIR="${2:-${ROOT}/out/qnx8_qemu}"
VM_DIR="${QNX_QEMU_VM_DIR:-${HOME}/qnx_root/qnx_qemu_vm}"

if [[ -z "${SDK_ROOT}" ]]; then
  for cand in ${HOME}/qnx_root/qnx800 ${HOME}/qnx_install/qnx800 ${HOME}/qnx800; do
    if [[ -f "${cand}/qnxsdp-env.sh" && -x "${cand}/host/linux/x86_64/usr/bin/qcc" ]]; then
      SDK_ROOT="${cand}"
      break
    fi
  done
fi

if [[ -z "${SDK_ROOT}" || ! -f "${SDK_ROOT}/qnxsdp-env.sh" ]]; then
  echo '{"ok":false,"status":"AWAITING_QNX800_SDK","message":"QNX SDP 8.0 not installed at $QNX_SDP_ROOT, ${HOME}/qnx_root/qnx800, ${HOME}/qnx_install/qnx800, or ${HOME}/qnx800"}'
  exit 2
fi

SRC_DIR="${ROOT}/src"
if [[ ! -d "${SRC_DIR}" ]]; then
  SRC_DIR="${ROOT}/src"
fi

mkdir -p "${OUT_DIR}" "${VM_DIR}"

# Default to x86_64 when startup-x86 is installed and startup-qemu-virt is absent
TARGET_MAKE="qnx_x86_64"
QNX_ARCH="x86_64"
QEMU_BIN="qemu-system-x86_64"
if [[ -f "${SDK_ROOT}/target/qnx/aarch64le/boot/sys/startup-qemu-virt" && "${QNX_FORCE_X86_64:-0}" != "1" ]]; then
  TARGET_MAKE="qnx_aarch64"
  QNX_ARCH="aarch64le"
  QEMU_BIN="qemu-system-aarch64"
fi

# Generate passwordless SSH key for non-interactive VM deployment
SSH_KEY="${VM_DIR}/id_ed25519"
if [[ ! -f "${SSH_KEY}" ]]; then
  ssh-keygen -t ed25519 -N "" -f "${SSH_KEY}" >/dev/null
fi

# NOTE: Mount ${HOME}/.qnx WRITABLE (never :ro!) so qcc/secpolcompile/mkqnximage license lock succeeds fast.
echo "=== [1/4] Cross-compiling all 5 QNX 8.0 ELF binaries via qcc (TARGET=${TARGET_MAKE}) ==="
docker run --rm --platform linux/amd64 \
  -v "${SDK_ROOT}:/opt/qnx800:ro" \
  -v "${HOME}/.qnx:/root/.qnx" \
  -v "${SRC_DIR}:/work/qnx_c11" \
  -v "${OUT_DIR}:/work/out" \
  ubuntu:22.04 \
  bash -lc "
    set -euo pipefail
    source /opt/qnx800/qnxsdp-env.sh
    qcc -V > /work/out/qcc_version.txt 2>&1
    make -C /work/qnx_c11 TARGET=qnx_aarch64 clean all > /work/out/qcc_build_aarch64.log 2>&1
    make -C /work/qnx_c11 TARGET=qnx_x86_64 all > /work/out/qcc_build_x86_64.log 2>&1
    if command -v secpolcompile >/dev/null 2>&1; then
      secpolcompile -o /work/out/secpol.bin /work/qnx_c11/qnx_rta.secpol > /work/out/secpolcompile.log 2>&1
      echo 'secpolcompile: OK' >> /work/out/secpolcompile.log
    else
      echo 'secpolcompile: NOT_INSTALLED_IN_SDP' > /work/out/secpolcompile.log
    fi
    ls -la /work/qnx_c11/build_qnx_aarch64 /work/qnx_c11/build_qnx_x86_64 /work/out/secpol.bin > /work/out/elf_listing.txt
    sha256sum /work/qnx_c11/build_qnx_x86_64/* /work/qnx_c11/build_qnx_aarch64/* /work/out/secpol.bin > /work/out/elf_sha256.txt
  "
(cd "${SRC_DIR}" && file build_qnx_aarch64/* build_qnx_x86_64/*) > "${OUT_DIR}/elf_file_info.txt" 2>&1 || true

# Build compact (<250 MB) official QNX 8.0 QEMU image via mkqnximage if not already built
if [[ ! -f "${VM_DIR}/output/ifs.bin" || ! -f "${VM_DIR}/output/disk-qemu.vmdk" ]]; then
  echo "=== [2/4] Building compact official QNX 8.0 ${QNX_ARCH} QEMU image via mkqnximage ==="
  docker run --rm --platform linux/amd64 \
    -v "${SDK_ROOT}:/opt/qnx800:ro" \
    -v "${HOME}/.qnx:/root/.qnx" \
    -v "${VM_DIR}:/vm" \
    -w /vm \
    ubuntu:22.04 \
    bash -lc "
      set -euo pipefail
      source /opt/qnx800/qnxsdp-env.sh
      /opt/qnx800/host/common/bin/mkqnximage \
        --type=qemu \
        --arch=${QNX_ARCH} \
        --hostname=qnx-rta-sentinel \
        --sys-size=64 \
        --data-size=64 \
        --ssh-ident=/vm/id_ed25519.pub \
        --noprompt --force --verbose=yes
    "
else
  echo "=== [2/4] Reusing compact QNX 8.0 QEMU image in ${VM_DIR}/output ==="
fi

echo "=== [3/4] Booting live QNX 8.0 VM via native ${QEMU_BIN} ==="
echo "QEMU_BIN=${QEMU_BIN} VM_DIR=${VM_DIR} TARGET=${TARGET_MAKE} ARCH=${QNX_ARCH}" > "${OUT_DIR}/qemu_launch_meta.txt"

if [[ "${QNX_ARCH}" == "x86_64" ]]; then
  QEMU_ARGS=(
    -m 1G -smp 1 -cpu max -nographic
    -kernel "${VM_DIR}/output/ifs.bin"
    -drive "file=${VM_DIR}/output/disk-qemu.vmdk,if=ide,id=drv0"
    -netdev "user,id=net0,hostfwd=tcp::2222-:22,hostfwd=tcp::9780-:9780"
    -device virtio-net-pci,netdev=net0
    -object rng-random,filename=/dev/urandom,id=rng0
    -device virtio-rng-pci,rng=rng0
  )
else
  QEMU_ARGS=(
    -M virt -cpu cortex-a57 -m 1G -smp 2 -nographic
    -kernel "${VM_DIR}/output/ifs.bin"
    -drive "file=${VM_DIR}/output/disk-qemu.vmdk,if=none,id=drv0"
    -device virtio-blk-device,drive=drv0
    -netdev "user,id=net0,hostfwd=tcp::2222-:22,hostfwd=tcp::9780-:9780"
    -device virtio-net-device,netdev=net0
    -object rng-random,filename=/dev/urandom,id=rng0
    -device virtio-rng-device,rng=rng0
  )
fi

"${QEMU_BIN}" "${QEMU_ARGS[@]}" > "${OUT_DIR}/qemu_serial.log" 2>&1 &
QEMU_PID=$!
trap 'kill "${QEMU_PID}" 2>/dev/null || true; wait "${QEMU_PID}" 2>/dev/null || true' EXIT

SSH_OPTS=(-i "${SSH_KEY}" -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o BatchMode=yes -o ConnectTimeout=2 -p 2222)
SCP_OPTS=(-i "${SSH_KEY}" -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o BatchMode=yes -P 2222)

READY=0
for i in $(seq 1 60); do
  if ssh "${SSH_OPTS[@]}" root@127.0.0.1 "echo SSH_OK" >/dev/null 2>&1; then
    READY=1
    echo "QNX 8.0 SSH ready in ${i}s"
    break
  fi
  sleep 1
done

if [[ "${READY}" -ne 1 ]]; then
  echo "QEMU QNX 8.0 SSH did not become ready within 60s; inspect ${OUT_DIR}/qemu_serial.log" >&2
  exit 3
fi

echo "=== [4/4] Deploying 5 ELF binaries + secpol.bin to live QNX 8.0 VM & running 5-mode chaos campaign ==="
scp "${SCP_OPTS[@]}" \
  "${SRC_DIR}/build_${TARGET_MAKE}/"* \
  "${SRC_DIR}/qnx_rta.secpol" \
  "${OUT_DIR}/secpol.bin" \
  root@127.0.0.1:/tmp/

# Background live persistent TCP NDJSON capture from host (distinct-tick wire proof)
python3 - "${OUT_DIR}/live_cockpit_transcript.log" <<'PY' &
import json, socket, sys, time
out_path = sys.argv[1]
frames = []
seen_ticks = set()
deadline = time.monotonic() + 20
while time.monotonic() < deadline and len(frames) < 8:
    try:
        with socket.create_connection(("127.0.0.1", 9780), timeout=1) as s:
            s.settimeout(2)
            buf = b""
            while time.monotonic() < deadline and len(frames) < 8:
                chunk = s.recv(4096)
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    txt = line.decode("utf-8", errors="ignore").strip()
                    if txt.startswith("{"):
                        try:
                            t = json.loads(txt).get("tick")
                        except Exception:
                            t = None
                        if t is not None and t in seen_ticks:
                            continue
                        if t is not None:
                            seen_ticks.add(t)
                        frames.append(txt)
    except OSError:
        time.sleep(0.25)
with open(out_path, "w", encoding="utf-8") as fp:
    for ln in frames:
        fp.write(ln + "\n")
PY
TCP_CAP_PID=$!

ssh "${SSH_OPTS[@]}" root@127.0.0.1 "
  set -e
  chmod +x /tmp/imu_tmr_resmgr /tmp/nav_eskf_resmgr /tmp/rta_gate_resmgr /tmp/actuator_supervisor /tmp/ai_adapt_cortex
  uname -a > /tmp/uname.txt
  /tmp/imu_tmr_resmgr > /tmp/imu.log 2>&1 </dev/null &
  IMU_PID=\$!
  /tmp/nav_eskf_resmgr > /tmp/nav.log 2>&1 </dev/null &
  NAV_PID=\$!
  /tmp/rta_gate_resmgr > /tmp/gate.log 2>&1 </dev/null &
  GATE_PID=\$!
  sleep 1
  /tmp/actuator_supervisor --ticks 2500 --chaos-suite --ai-bin /tmp/ai_adapt_cortex --cockpit-bind 0.0.0.0 --cockpit-port 9780 --raw-lat-out /tmp/raw_msgsend_rtt_ns.json --summary-out /tmp/qemu_campaign_raw.json > /tmp/sup.log 2>&1 </dev/null &
  SUP_PID=\$!
  sleep 1
  pidin -F '%a %b %N %p %J %H' > /tmp/pidin.txt 2>&1 || pidin -F '%a %b %p %n' > /tmp/pidin.txt 2>&1
  for _try in 1 2 3 4 5; do
    AI_PID=\$(pidin -F '%a %n' | grep ai_adapt_cortex | head -n 1 | awk '{print \$1}' || true)
    if [ -n \"\${AI_PID}\" ]; then
      pidin -p \"\${AI_PID}\" ab > /tmp/pidin_abilities.txt 2>&1 || true
      if grep -q -- '--L-' /tmp/pidin_abilities.txt 2>/dev/null; then
        break
      fi
    fi
    sleep 1
  done
  wait \${SUP_PID}
  echo 'SUPERVISOR_COMPLETE_OK' >> /tmp/sup.log
  kill \${IMU_PID} \${NAV_PID} \${GATE_PID} 2>/dev/null || true
"
wait "${TCP_CAP_PID}" 2>/dev/null || true

scp "${SCP_OPTS[@]}" \
  root@127.0.0.1:/tmp/uname.txt \
  root@127.0.0.1:/tmp/pidin.txt \
  root@127.0.0.1:/tmp/pidin_abilities.txt \
  root@127.0.0.1:/tmp/raw_msgsend_rtt_ns.json \
  root@127.0.0.1:/tmp/qemu_campaign_raw.json \
  root@127.0.0.1:/tmp/sup.log \
  "${OUT_DIR}/"
