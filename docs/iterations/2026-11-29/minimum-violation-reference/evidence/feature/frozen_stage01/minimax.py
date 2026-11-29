"""Finite affine-envelope minimax for the infeasible scalar-reference branch.

Minimize max_j |base_j + alpha*direction_j|/bound_j on [0,1]. The ten signed
normalized lines form a convex piecewise-linear envelope; a minimum occurs at
an endpoint or a pairwise line intersection. Existing feasible behavior is not
implemented or changed here. This helper is not a physical actuator model.
"""
import numpy as np


def minimax_scale(base_command,reference_command,bounds):
    values=[]
    for value,name in [(base_command,'base'),(reference_command,'direction'),(bounds,'bounds')]:
        a=np.asarray(value,float)
        if a.shape!=(5,) or not np.isfinite(a).all():raise ValueError(f'{name}: five finite values required')
        values.append(a.copy())
    base,direction,cap=values
    if np.any(cap<=0):raise ValueError('bounds must be positive')
    # Extended precision reduces ambiguous flat-envelope ties. The fixed
    # floating comparison below concerns roundoff, not a controller parameter.
    dtype=np.longdouble
    b=base.astype(dtype)/cap.astype(dtype);m=direction.astype(dtype)/cap.astype(dtype)
    intercepts=np.r_[b,-b];slopes=np.r_[m,-m]
    candidates=[dtype(0),dtype(1)]
    for j in range(10):
        for k in range(j+1,10):
            denominator=slopes[j]-slopes[k]
            if denominator==0:continue
            a=(intercepts[k]-intercepts[j])/denominator
            if np.isfinite(a) and 0<=a<=1:candidates.append(a)
    candidates=np.unique(np.asarray(candidates,dtype=dtype))
    peaks=np.max(intercepts[:,None]+slopes[:,None]*candidates[None,:],axis=0)
    minimum=np.min(peaks)
    tolerance=dtype(32)*np.finfo(dtype).eps*max(dtype(1),abs(minimum))
    tied=np.flatnonzero(peaks<=minimum+tolerance)
    selected=int(tied[np.argmax(candidates[tied])]);alpha=float(candidates[selected])
    actual_peak=np.max(np.abs(b+dtype(alpha)*m))
    return alpha,dict(alpha=alpha,minimum_candidate_normalized_peak=float(minimum),
        selected_normalized_peak=float(actual_peak),native_normalized_peak=float(np.max(abs(b+m))),
        zero_reference_normalized_peak=float(np.max(abs(b))),candidate_count=len(candidates),
        numerical_tie_count=len(tied),numerical_tie_tolerance=float(tolerance),
        candidate_scales=np.asarray(candidates,float),candidate_normalized_peaks=np.asarray(peaks,float),
        selection='Largest alpha among extended-precision envelope minima within fixed roundoff tolerance',
        qualification='Minimax normalized request, not guaranteed feasible torque or improved physical behavior')
