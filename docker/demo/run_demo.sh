#!/bin/bash
# Headless EAO-SLAM demo on TUM fr3_long_office_household (replication helper).
#
#   run_demo.sh [mode]      mode: Full (default) | EAO | IoU | NP | NA | LineAndiForest | iForest | None
#
# Environment:
#   EAO_SEQ        path of the extracted TUM sequence (default /data/rgbd_dataset_freiburg3_long_office_household)
#   EAO_OUT_DIR    output directory (default: a new temporary directory)
#   EAO_MAX_FRAMES optional limit on the number of frames
#   EAO_SKIP_LINE3DPP  1 (default) skips the final Line3D++ 3D-line reconstruction, which aborts
#                  with heap corruption in this build; set it to 0 to run it anyway
# The Pangolin/OpenCV viewers run inside a virtual X server (Xvfb).
set -eo pipefail

MODE="${1:-Full}"
SEQ="${EAO_SEQ:-/data/rgbd_dataset_freiburg3_long_office_household}"
if [ ! -f "${SEQ}/rgb.txt" ]; then
    echo "[demo] TUM sequence not found at ${SEQ}; mount it with -v <data>:/data" >&2
    echo "[demo] RESULT: FAIL"
    exit 1
fi
EAO_OUT_DIR="${EAO_OUT_DIR:-$(mktemp -d)}"
export EAO_OUT_DIR
mkdir -p "${EAO_OUT_DIR}"

if [ "${EAO_SKIP_LINE3DPP:-1}" = "0" ]; then
    unset EAO_SKIP_LINE3DPP
else
    export EAO_SKIP_LINE3DPP=1
fi

cd "${EAO_ROOT:-/eao}"
echo "[demo] EAO-SLAM mode ${MODE}, sequence ${SEQ}, outputs in ${EAO_OUT_DIR}"
set +e
xvfb-run -a -s "-screen 0 1280x1024x24" ./docker/demo/build/eao_demo "${MODE}" "${SEQ}" \
    > "${EAO_OUT_DIR}/slam.log" 2>&1
rc=$?
set -e
grep -aE "^\[demo\]|New Map created|Loop detected|saved semi dense|Fail|rror|Abort|fault" "${EAO_OUT_DIR}/slam.log" || true
if [ "${rc}" -ne 0 ]; then
    echo "[demo] eao_demo exited with code ${rc} (full log: ${EAO_OUT_DIR}/slam.log)"
    echo "[demo] RESULT: FAIL"
    exit "${rc}"
fi

python3 docker/demo/evaluate.py "${EAO_OUT_DIR}/KeyFrameTrajectory.txt" data/groundtruth.txt \
    "${EAO_OUT_DIR}/objects.txt"
