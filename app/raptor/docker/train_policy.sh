#!/bin/bash
set -euo pipefail
MODE=${1:-full}
ROOT=/artifacts/work
BUILD=/artifacts/build
rm -rf "$ROOT" "$BUILD"
mkdir -p "$ROOT" "$BUILD"
cp -a /raptor/training/. "$ROOT"
cp -a /raptor/rl_tools/include "$ROOT"
cp -a /data/. "$ROOT"
cmake -S "$ROOT" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release \
  -DRL_TOOLS_ENABLE_TARGETS=ON \
  -DRL_TOOLS_EXPERIMENTAL=ON \
  -DRL_TOOLS_ENABLE_HDF5=ON \
  -DRL_TOOLS_ENABLE_JSON=ON \
  -DRL_TOOLS_ENABLE_TENSORBOARD=ON \
  -DRL_TOOLS_ENABLE_GIT_DIFF=OFF \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build "$BUILD" --target foundation_policy_pre_training_sample_dynamics_parameters foundation_policy_pre_training foundation_policy_post_training -j"$(nproc)"
cd "$ROOT"
"$BUILD/src/foundation_policy/foundation_policy_pre_training_sample_dynamics_parameters"
if [ "$MODE" = smoke ]; then
  exit
fi
seq 0 999 | xargs -P "$(nproc)" -I {} "$BUILD/src/foundation_policy/foundation_policy_pre_training" "./src/foundation_policy/dynamics_parameters/{}.json"
"$BUILD/src/foundation_policy/foundation_policy_post_training"
