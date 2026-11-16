#!/bin/bash
# Builds PX4 FMUv6C firmware with the pinned RAPTOR policy module and proves the policy/inference
# code is linked into the ELF. Artifacts and evidence are written to /artifacts.
set -euo pipefail

ART=${ART:-/artifacts}
PX4=$(pwd)                    # /raptor/px4/px4_autopilot
EXTERNAL_MODULES=$(cd ../external_modules && pwd)
RL_TOOLS_ROOT=${RL_TOOLS_ROOT:-/raptor/rl_tools}
test -d "$RL_TOOLS_ROOT/include/rl_tools" ||
    { echo "RL-Tools headers missing at $RL_TOOLS_ROOT" >&2; exit 1; }
BUILD=$PX4/build/px4_fmu-v6c_default
mkdir -p "$ART"

test -s "$EXTERNAL_MODULES/src/modules/rl_tools_policy/blob/policy.h" ||
    { echo "pinned policy header missing" >&2; exit 1; }

# `make distclean` is not used: it runs `git submodule deinit --force .`, which would tear down the
# pinned recursive checkout in the bind-mounted source tree. Instead drop the build directory and the
# generated NuttX configuration (which hard-codes absolute paths) like distclean's `git clean -X` does.
rm -rf "$BUILD"
for tree in platforms/nuttx/NuttX/apps platforms/nuttx/NuttX/nuttx; do
    git -C "$tree" clean --force -dX
done
make px4_fmu-v6c_default EXTERNAL_MODULES_LOCATION="$EXTERNAL_MODULES" \
    RL_TOOLS_ROOT="$RL_TOOLS_ROOT" -j"$(nproc)" 2>&1 | tee "$ART/build.log"

test -s "$BUILD/px4_fmu-v6c_default.px4" -a -s "$BUILD/px4_fmu-v6c_default.elf" ||
    { echo "firmware artifacts missing" >&2; exit 1; }

for source in RLtoolsPolicy.cpp rl_tools_adapter.cpp; do
    grep -q "rl_tools_policy/$source" "$BUILD/compile_commands.json" ||
        { echo "$source not in the build graph" >&2; exit 1; }
done

arm-none-eabi-nm -C "$BUILD/px4_fmu-v6c_default.elf" > "$ART/symbols.txt"
for symbol in rl_tools_policy_main \
    rl_tools_inference_applications_l2f_checkpoint_name \
    rl_tools_inference_applications_l2f_control \
    rl_tools_inference_applications_l2f_reset \
    rl_tools_inference_applications_l2f_test; do
    grep -q " $symbol\$" "$ART/symbols.txt" || { echo "missing symbol $symbol" >&2; exit 1; }
done

cp "$BUILD/px4_fmu-v6c_default.px4" "$BUILD/px4_fmu-v6c_default.elf" "$ART/"
POLICY_HEADER=$EXTERNAL_MODULES/src/modules/rl_tools_policy/blob/policy.h
{
    grep -v '^#' /raptor/UPSTREAM.txt
    echo "px4_autopilot_head $(git -C "$PX4" rev-parse HEAD)"
    echo "policy.h $(sha256sum "$POLICY_HEADER" | cut -d' ' -f1)"
    echo "compiler $(arm-none-eabi-gcc --version | head -1)"
} > "$ART/provenance.txt"
(cd "$ART" && sha256sum px4_fmu-v6c_default.px4 px4_fmu-v6c_default.elf > SHA256SUMS)
echo "px4 firmware ok: $ART/px4_fmu-v6c_default.px4"
