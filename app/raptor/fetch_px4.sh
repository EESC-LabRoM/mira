#!/bin/bash
# Clones the pinned PX4-Autopilot into raptor/px4/px4_autopilot (gitignored, ~1.5 GB).
# The RAPTOR-specific glue (external_modules, params, sysid, tools) is tracked in this
# repository; only the upstream autopilot and its NuttX submodules are fetched.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
URL=$(awk '$1=="px4_autopilot"{print $2}' "$HERE/UPSTREAM.txt")
REV=$(awk '$1=="px4_autopilot"{print $3}' "$HERE/UPSTREAM.txt")
DEST=$HERE/px4/px4_autopilot
test -n "$URL" -a -n "$REV" || { echo "px4_autopilot pin missing from UPSTREAM.txt" >&2; exit 1; }
[ -d "$DEST/.git" ] || git clone "$URL" "$DEST"
git -C "$DEST" -c fetch.recurseSubmodules=false fetch origin "$REV"
git -C "$DEST" -c fetch.recurseSubmodules=false fetch https://github.com/PX4/PX4-Autopilot.git --tags
git -C "$DEST" checkout --detach "$REV"
git -C "$DEST" submodule update --init --recursive
echo "px4_autopilot at $REV"
