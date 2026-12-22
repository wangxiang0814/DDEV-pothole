"""Classical side-balanced load-aware allocation and low-speed slip feedback."""
import numpy as np


def allocate_torque(total,loads,slip,yaw_error,yaw_rate,friction,radii,slip_gain=180.,*,priority=None):
    loads=np.maximum(np.asarray(loads,float),0)
    radii=np.asarray(radii,float); slip=np.asarray(slip,float)
    if loads.shape!=(4,) or radii.shape!=(4,) or slip.shape!=(4,) or not np.isfinite(np.r_[total,loads,slip,yaw_error,yaw_rate,friction,radii]).all():
        raise ValueError('finite four-wheel allocation required')
    capacity=np.where(loads>150,np.minimum(500,.65*max(0,friction)*loads*radii),0)
    preference=loads
    if priority is not None:
        priority=np.asarray(priority,float)
        if priority.shape!=(4,) or not np.isfinite(priority).all() or np.any((priority<=0.)|(priority>1.)):
            raise ValueError('four positive torque allocation weights required')
        preference=loads*priority
    moment=np.clip(-80*yaw_error-25*yaw_rate,-abs(total)*.15,abs(total)*.15)
    requested=((total-moment)/2,(total+moment)/2)
    result=np.zeros(4)
    for indices,target in zip(([0,2],[1,3]),requested):
        indices=np.asarray(indices); weight=preference[indices]*(capacity[indices]>0)
        if weight.sum()<=0: continue
        remaining=target
        for _ in range(3):
            free=abs(result[indices])<capacity[indices]-1e-8
            w=weight*free
            if w.sum()<=0: break
            before=result[indices].copy()
            result[indices]=np.clip(before+remaining*w/w.sum(),-capacity[indices],capacity[indices])
            remaining-=sum(result[indices]-before)
    return np.clip(result-np.where(capacity>0,slip_gain*slip,0),-capacity,capacity)


def transfer_contact_torque(desired, authority, trust):
    """Recover available torque on the same side after contact-dependent limits."""
    nominal = np.clip(desired, -authority, authority)
    for side in ([0,2], [1,3]):
        preferred = trust[side] == trust[side].max()
        if not preferred.all():
            nominal[side] *= trust[side] / trust[side].max()
        remaining = float(np.sum(desired[side]-nominal[side]))
        direction = 1. if remaining>=0. else -1.
        room = authority[side]-direction*nominal[side]
        for eligible in (preferred, ~preferred):
            available=room*eligible
            total=float(available.sum())
            if total>0.:
                addition=min(total,abs(remaining))
                nominal[side] += direction*(addition/total)*available
                remaining -= direction*addition
    return nominal


def flat_road_torque(total, authority, slip, cutoff_m_s):
    """Allocate equal left/right torque on each axle using shared grip."""
    direction = np.sign(total)
    grip = np.clip((cutoff_m_s - direction*slip)/(cutoff_m_s-.055),0.,1.)
    capacity = (authority*grip).reshape(2, 2).min(axis=1)
    total_capacity = float(capacity.sum())
    if total_capacity <= 0.:
        return np.zeros(4)
    return direction*np.repeat(capacity*min(abs(total)/2./total_capacity,1.),2)


def slip_limited_torque(request, authority, slip, cutoff_m_s):
    """Transfer drive/brake to a gripping wheel on the same side.

    This governor can remove torque or transfer compatible demand. Wheel-speed
    error alone cannot reverse the sign of the longitudinal request.
    """
    direction = np.sign(float(request.sum()))
    demand = np.maximum(direction * request, 0.)
    traction = np.clip((cutoff_m_s - direction * slip) / (cutoff_m_s - .055), 0., 1.)
    available = authority * traction
    output = np.minimum(demand, available)
    for side in ([0, 2], [1, 3]):
        room = available[side] - output[side]
        total_room = float(room.sum())
        if total_room > 0.:
            delivered = min(total_room, float((demand[side] - output[side]).sum()))
            output[side] += delivered * room / total_room
    side_totals = np.array([output[0] + output[2], output[1] + output[3]])
    side = [0, 2] if side_totals[0] > side_totals[1] else [1, 3]
    maximum = side_totals.min() + 35.
    if side_totals.max() > maximum:
        output[side] *= maximum / side_totals.max()
    return direction * output
