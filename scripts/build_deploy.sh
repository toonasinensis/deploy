#!/usr/bin/env bash
set -euo pipefail
project="$(cd -- "$(dirname -- "$0")/.." && pwd)"
build="${BUILD_DIR:-$project/build}"
cmake -S "$project" -B "$build" -DCMAKE_BUILD_TYPE=Release \
 -DFORCE_PURE_CMAKE=ON -DBUILD_VR_CONTROL=OFF -DBUILD_AUDIO=OFF \
 -DBUILD_TESTS=OFF -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DENABLE_PINOCCHIO=OFF
cmake --build "$build" --target run_rl_controller leju-hardware leju-mujoco-sim lejusdk_recorder leju-joystick -j "${BUILD_JOBS:-4}"
