#!/bin/bash
set -euo pipefail
PX4=/raptor/px4/px4_autopilot
EXTERNAL_MODULES=/raptor/px4/external_modules
RL_TOOLS_ROOT=${RL_TOOLS_ROOT:-/raptor/rl_tools}
cd "$PX4"
make px4_sitl_default EXTERNAL_MODULES_LOCATION="$EXTERNAL_MODULES" RL_TOOLS_ROOT="$RL_TOOLS_ROOT" -j"$(nproc)"
cd build/px4_sitl_default
exec bin/px4 -d rootfs -s etc/init.d-posix/rcS
