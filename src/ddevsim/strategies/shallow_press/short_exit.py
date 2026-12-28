"""Short, axle-wide pit exit assistance. Torque in N m, distances in m."""

import numpy as np

REVISION = "short3"
FRONT_RELIEF_N = 900.0
TRANSFER_NM = 30.0
SLIP_GAIN = 75.0


def weight(length_m, width_m, depth_m, kph):
    if width_m < 1.70 or not 0.03 < depth_m < 0.05:
        return 0.0
    length = max(0.0, min(1.0, (0.58 - length_m) / 0.04))
    speed = max(0.0, min(1.0, (kph - 1.90) / 0.15))
    return (1.0 - abs(depth_m - 0.04) / 0.01) * length * speed


def relief(remaining,load,scale):
    # Relieve the leading axle before the contact patch reaches the rising lip.
    # Fade out the pull for a lightly loaded tire, keeping all contact guards.
    w = np.clip(1.0-abs(remaining[:2]-0.142)/0.095,0.,1.)
    return FRONT_RELIEF_N*scale*w*w*(3.-2.*w)*np.clip((load-1500.)/900.,0.,1.)


def redistribute(torque, capacity, slip, remaining, scale):
    """Move positive drive to the same-side rear tire, preserving side totals."""
    # Smoothly build rear assistance before contact with the exit lip.
    pulse = np.clip((0.075 - abs(remaining[:2] - 0.12)) / 0.055, 0.0, 1.0)
    pulse = pulse * pulse * (3.0 - 2.0 * pulse)
    request = scale * pulse * (TRANSFER_NM + SLIP_GAIN * np.clip(slip[:2], 0.0, 0.20))
    # Leave rear braking and loss of contact under the original controller.
    available = np.where(
        (torque[2:] >= 0) & (slip[2:] < 0.12), capacity[2:] - torque[2:], 0.0
    )
    delta = np.maximum(0.0, np.minimum(request, np.minimum(torque[:2], available)))
    return torque + np.r_[-delta, delta]
