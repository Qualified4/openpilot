#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

# models get lower priority than ui
# - ui is ~5ms
# - modeld is 20ms
# - DM is 10ms
# in order to run ui at 60fps (16.67ms), we need to allow
# it to preempt the model workloads. we have enough
# headroom for this until ui is moved to the CPU.
export QCOM_PRIORITY=12

# The one AGNOS rule for launch_chffrplus.sh, updated and the Rust launcher:
# the device model picks the AGNOS version and its manifest (relative to the
# checkout). C3 (tici) stays on the Carrot 19.8 build; only C3X (tizi) and
# comma four (mici) get official 20.8. An unknown or unreadable model gets
# neither, and every caller then skips the AGNOS update.
AGNOS_MODEL="$(tr -d '\000\r\n' 2>/dev/null < "${AGNOS_MODEL_FILE:-/sys/firmware/devicetree/base/model}" | tr '[:upper:]' '[:lower:]')"
case "${AGNOS_MODEL#comma }" in
  c3|tici)
    AGNOS_MODEL_VERSION="19.8-carrot-bt1"
    export AGNOS_MANIFEST="openpilot/system/hardware/tici/agnos-tici.json"
    ;;
  tizi|mici)
    AGNOS_MODEL_VERSION="20.8"
    export AGNOS_MANIFEST="openpilot/system/hardware/tici/agnos.json"
    ;;
  *)
    AGNOS_MODEL_VERSION=""
    export AGNOS_MANIFEST=""
    ;;
esac
# Always from the model, so an inherited AGNOS_VERSION cannot pair with the
# other model's manifest.
export AGNOS_VERSION="$AGNOS_MODEL_VERSION"
unset AGNOS_MODEL AGNOS_MODEL_VERSION

export STAGING_ROOT="/data/safe_staging"
