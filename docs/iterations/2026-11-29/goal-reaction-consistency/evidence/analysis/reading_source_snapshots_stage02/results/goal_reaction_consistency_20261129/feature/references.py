"""Pure feedback-private reaction-shell reference map."""
import numpy as np

def private_reference(native,measured,free,ramp,eligible):
    raw=np.asarray(native,float);rates=np.asarray(measured,float)
    if raw.shape!=(9,) or rates.shape!=(9,) or not np.isfinite(np.r_[raw,rates,ramp]).all():raise ValueError('finite9D references/rates')
    if not 0<=ramp<=1 or any(j not in (1,2) for j in free) or len(set(free))!=len(free):raise ValueError('registered shell indices and ramp')
    used=raw.copy()
    if eligible and ramp>0:
        for j in free:used[6+j]=raw[6+j]+ramp*(rates[6+j]-raw[6+j])
    return used
