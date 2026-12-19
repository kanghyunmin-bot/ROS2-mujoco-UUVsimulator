"""Paired changes in force and moment for a displaced linear drag element."""

from math import isfinite


def shifted_resistance(velocity, angular_rate, damping, arm):
    """Return force and moment deltas relative to centered linear damping.

    The signed arm is the derivative of the point speed along the drag axis
    with respect to the chosen body rate. For surge and pitch it is z, for
    heave and pitch it is -x, for surge and yaw it is -y, and for sway and
    yaw it is x. The caller adds these deltas once to the centered load.
    Net power of the element equals -damping * (velocity + arm * rate)^2.
    """
    if (not all(map(isfinite, (velocity, angular_rate, damping, arm))) or
            damping < 0 or abs(arm) > .15):
        raise ValueError("Invalid drag state, damping, or signed lever")
    correction = -damping * arm * angular_rate
    moment = -arm * damping * (velocity + arm * angular_rate)
    if not isfinite(correction) or not isfinite(moment):
        raise ValueError("Non-finite resistance")
    return correction, moment
