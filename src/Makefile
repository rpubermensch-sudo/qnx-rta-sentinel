# SPDX-License-Identifier: MIT | QNX-RTA Sentinel (QNX 8.0 Real-Time Runtime Assurance)
# Targets (strictly validated; unknown TARGET fails loudly — M01/M7):
#   make TARGET=qnx_aarch64   (QNX SDP 8.0 qcc -Vgcc_ntoaarch64le)
#   make TARGET=qnx_x86_64    (QNX SDP 8.0 qcc -Vgcc_ntox86_64)
#   make TARGET=host_ci       (Host CI unit-test twin only: cc -std=c11 -Wall -Wextra -Werror)

TARGET ?= host_ci
BUILD_DIR ?= build_$(TARGET)

ifeq ($(TARGET),qnx_aarch64)
  CC := qcc
  CFLAGS := -Vgcc_ntoaarch64le -std=c11 -O2 -Wall -Wextra -Werror -D_QNX_SOURCE
  LDFLAGS := -lsocket
else ifeq ($(TARGET),qnx_x86_64)
  CC := qcc
  CFLAGS := -Vgcc_ntox86_64 -std=c11 -O2 -Wall -Wextra -Werror -D_QNX_SOURCE
  LDFLAGS := -lsocket
else ifeq ($(TARGET),host_ci)
  CC := cc
  CFLAGS := -std=c11 -O2 -Wall -Wextra -Werror -DQNX_RTA_HOST_SIM=1
  LDFLAGS :=
else
  $(error Unsupported TARGET=$(TARGET); must be one of qnx_aarch64, qnx_x86_64, host_ci)
endif

BINS := $(BUILD_DIR)/imu_tmr_resmgr $(BUILD_DIR)/nav_eskf_resmgr $(BUILD_DIR)/rta_gate_resmgr $(BUILD_DIR)/actuator_supervisor $(BUILD_DIR)/ai_adapt_cortex

all: $(BINS)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/imu_tmr_resmgr: imu_tmr_resmgr.c qnx_rta_abi.h qnx_rta_math.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ imu_tmr_resmgr.c $(LDFLAGS)

$(BUILD_DIR)/nav_eskf_resmgr: nav_eskf_resmgr.c qnx_rta_abi.h qnx_rta_math.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ nav_eskf_resmgr.c $(LDFLAGS)

$(BUILD_DIR)/rta_gate_resmgr: rta_gate_resmgr.c qnx_rta_abi.h qnx_rta_math.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ rta_gate_resmgr.c $(LDFLAGS)

$(BUILD_DIR)/actuator_supervisor: actuator_supervisor.c qnx_rta_abi.h qnx_rta_math.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ actuator_supervisor.c $(LDFLAGS)

ai_adapt: $(BUILD_DIR)/ai_adapt_cortex

$(BUILD_DIR)/ai_adapt_cortex: ai_adapt_cortex.c ai_adapt_kernel.h ai_adapt_weights.h qnx_rta_abi.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ ai_adapt_cortex.c $(LDFLAGS)

clean:
	rm -rf build_qnx_aarch64 build_qnx_x86_64 build_host_ci

.PHONY: all ai_adapt clean
