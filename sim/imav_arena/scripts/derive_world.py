#!/usr/bin/env python3
"""
derive_world.py — entry point for the arena world derivation.

    ros2 run imav_arena derive_world.py
    ros2 run imav_arena derive_world.py --out-dir /tmp/arena_gz
    ros2 run imav_arena derive_world.py --source /path/to/other_arena.sdf

Writes `<out-dir>/arena_world.sdf`, the Garden-flyable copy of the shipped
`arena.sdf`, and prints the system plugins and environment elements it contains
so the result can be eyeballed without opening the file.

All the logic lives in imav_arena/derive_world.py; this file only exists because
the house packaging style installs executables as scripts (see CMakeLists.txt).
Launch files import the module directly and never go through here.
"""

import sys

from imav_arena.derive_world import main

if __name__ == "__main__":
    sys.exit(main())
