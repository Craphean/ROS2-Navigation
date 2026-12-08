"""Timestamp validation shared by the Noetic chassis interfaces."""
import math
import time

MAX_AGE = .25


def host_monotonic():
    return time.clock_gettime(time.CLOCK_MONOTONIC)


def fresh(stamp, now):
    return math.isfinite(stamp) and 0 <= now - stamp <= MAX_AGE
