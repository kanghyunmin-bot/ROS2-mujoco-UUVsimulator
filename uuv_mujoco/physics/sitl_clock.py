"""Optional integer-tick timebase for a paced 2 kHz local SITL plant."""
import math


def tick_time(seconds):
    """Correct sub-ns accumulation error, preserving off-grid resets and invalid states."""
    if not math.isfinite(seconds):
        return seconds
    nominal = round(seconds * 2000) / 2000
    return nominal if abs(nominal - seconds) <= 1.e-9 else seconds
