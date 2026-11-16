"""Monotonic seconds for deadlines, wall by default.

Under use_sim_time the node clock replaces it, so every deadline in the tree
stretches with the simulation instead of expiring against wall time.
"""
import time

_source = time.monotonic


def now():
    return _source()


def bind(source):
    global _source
    _source = source
