import os
import sys

from paths import ARENA, HOTSPOT, IMAV_BT, REPO

for path in (
    IMAV_BT,
    os.path.join(IMAV_BT, "scripts"),
    ARENA,
    HOTSPOT,
    os.path.join(REPO, "adapters", "perception", "baby_counter"),
    os.path.join(REPO, "adapters", "perception", "gt_gate_detector"),
):
    sys.path.insert(0, path)
