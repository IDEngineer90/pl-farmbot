#!/usr/bin/env bash
# Build and simulate only. No device opening, PL startup or dispatch.
set -euo pipefail
cd "$(dirname "$0")/.."
python=python3
if [[ -x .venv/bin/python ]]; then python=.venv/bin/python; fi
unset ROVER_PHASE4_LIVE ROVER_GNSS_VO ROVER_RTAB_RGBD ROVER_RTAB_FEED
"$python" -m py_compile PL3.7.py mapping/*.py
"$python" -m unittest -v test_frame_feed test_native_mapping test_mapping_sessions test_localization_default test_exploration test_navigation_mission test_autonomy_envelope
cmake -S mapping -B build/mapping -DCMAKE_BUILD_TYPE=Release
cmake --build build/mapping --target pl_rgbd_worker --parallel 2
echo "Simulated checks and native build passed. Camera and motion remain untested."
