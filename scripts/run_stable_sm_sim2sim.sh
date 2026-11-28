#!/usr/bin/env bash
# Offline simulation only: native policy subprocess has no SDK/DDS linkage.
set -euo pipefail
project="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
artifacts="${LEJU_STABLE_SM_ARTIFACT_ROOT:-$project/artifacts}"
runtime="${LEJU_STABLE_SM_RUNTIME:-$project/runtime/stable_sm}"
python="${LEJU_STABLE_SM_PYTHON:-python3}"
bundle="${LEJU_STABLE_SM_BUNDLE:-$runtime/bundle}"
build="${LEJU_STABLE_SM_BUILD:-$project/build_stable_sm}"
output="${LEJU_STABLE_SM_OUTPUT:-$artifacts/validation/recovery/$(date +%Y%m%d_%H%M%S)_leju_stable_sm_sim2sim}"
deps="${LEJU_STABLE_SM_MUJOCO_PYTHONPATH:-}"
eigen="${EIGEN3_INCLUDE_DIR:-/usr/include/eigen3}"
mkdir -p "$output" "$build"
cmake_args=(-S "$project/src/leju-controllers/leju-rl-controller/tools/stable_sm"
  -B "$build" -DCMAKE_BUILD_TYPE=Release)
if [[ -d "$eigen/Eigen" ]]; then
  cmake_args+=(-DEIGEN3_INCLUDE_DIR="$eigen")
fi
cmake "${cmake_args[@]}" > "$output/configure.log" 2>&1 || { cat "$output/configure.log"; exit 1; }
cmake --build "$build" -j 2 > "$output/build.log" 2>&1 || { cat "$output/build.log"; exit 1; }
export PYTHONPATH="$project/src/leju-mujoco-sim/python:$deps${PYTHONPATH:+:$PYTHONPATH}"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
"$python" - "$bundle" "$build/stable_sm_offline" "$output/config.json" <<'PY'
import json
from pathlib import Path
import sys
bundle, binary, config = map(Path, sys.argv[1:])
if not (bundle / 'actor.onnx').is_file():
    raise FileNotFoundError(f'Missing exported bundle: {bundle}')
config.write_text(json.dumps(dict(bundle=str(bundle.resolve()), binary=str(binary.resolve()),
                                 initial_pose='supine', mujoco_version='3.16.0'), indent=2) + '\n')
PY
echo "Sim2sim only | external StableSM bundle | output: $output"
cd "$output"
exec "$python" -m leju_stable_sm.sim2sim --config "$output/config.json" --output "$output" --torque-speed-curves "$project/config/stable_sm_torque_speed.json" "$@"
