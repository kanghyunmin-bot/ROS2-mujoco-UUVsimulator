"""Effective yaw arm calibration for a Standard-six offline sensitivity trial."""
from math import isfinite
from typing import Mapping


def paired_yaw_scales(gains: Mapping[str, float], efficiency: float,
                      balance: float) -> dict[str, float]:
    """Blend the installed horizontal yaw contributions toward left/right parity.

    Equal pre-gain thrust magnitudes on opposing arms produce zero yaw when
    balance is one and arm lengths agree. Only the existing moment correction
    hook consumes these factors. Translational thrust and RPM stay unchanged.
    This is an effective model, not a measured propeller or geometric arm.
    """
    if not (0. < efficiency <= 1. and 0. <= balance <= 1.):
        raise ValueError("Invalid yaw efficiency or balance")
    result = {}
    for pair in (("yaw_rf", "yaw_lf"), ("yaw_rr", "yaw_lr")):
        if any(key not in gains or not isfinite(gains[key]) or gains[key] <= 0
               for key in pair):
            raise ValueError("Expected four finite positive horizontal gains")
        mean = .5 * gains[pair[0]] + .5 * gains[pair[1]]
        for key in pair:
            factor = efficiency * ((1. - balance) + balance * (mean / gains[key]))
            if not isfinite(factor) or factor <= 0.:
                raise ValueError("Invalid effective yaw arm")
            result[key] = factor
    return result
