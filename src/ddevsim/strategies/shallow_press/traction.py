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
