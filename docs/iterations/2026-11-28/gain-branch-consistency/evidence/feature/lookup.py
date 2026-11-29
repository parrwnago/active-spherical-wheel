"""I96 proposed shell-bank branch lookup; no new gains or plant prediction.

Pure NumPy, suitable for a separately registered causal probe.  Native lookup
interpolates through a support family's missing polar interval.  This variant
uses the existing shell sub-bank on the same motor-lever branch as the current
shaft. Belts keep native lookup. Ordinary shaft feedback is supplied unchanged.

This is a geometric scheduling hypothesis, not a stability proof. Near the
physical lever singularity branch selection is discontinuous; no hysteresis,
gain-rate guarantee, or robust region of attraction is claimed.
"""
import numpy as np


def near_interval(phase, low, high):
    return min((phase, phase-2*np.pi, phase+2*np.pi),
               key=lambda value:max(low-value, 0., value-high))


def interpolate(phases, gains, phase):
    local=near_interval(float(phase), float(phases[0]), float(phases[-1]))
    index=int(np.searchsorted(phases,local))
    lo,hi=max(0,index-1),min(len(phases)-1,index)
    fraction=np.clip((local-phases[lo])/max(phases[hi]-phases[lo],1e-9),0.,1.)
    return (1-fraction)*gains[lo]+fraction*gains[hi],dict(
        phase_local_rad=float(local), phase_low_rad=float(phases[lo]),
        phase_high_rad=float(phases[hi]), fraction=float(fraction))


class BranchGainLookup:
    def __init__(self,supports):
        self.supports={}
        for name,(phases,gains) in supports.items():
            phases=np.asarray(phases,float);gains=np.asarray(gains,float)
            if phases.ndim!=1 or not len(phases) or gains.shape!=(len(phases),5,18):
                raise ValueError('Expected sorted phases and (n,5,18) gains')
            if np.any(np.diff(phases)<=0):raise ValueError('Phases must increase')
            self.supports[name]=(phases.copy(),gains.copy())

    def lookup(self,phase,loads,shaft,ordinary_shaft_row,mode='restricted'):
        """Return scheduled K and inspectable per-family branch metadata.

        `native` uses the original world/support phase interpolation.
        `shaft_only` uses actual shaft as the phase for every support family.
        `restricted` keeps that original phase, restricts each SHELL family to
        same-sign cos(bank phase) as cos(actual shaft), then interpolates/clamps
        within that branch. No rows are sign-flipped or manually retuned.
        """
        if mode not in ('native','restricted','shaft_only'):raise ValueError(mode)
        lever=float(np.cos(shaft));sign=1 if lever>1e-12 else -1 if lever< -1e-12 else 0
        gain=np.zeros((5,18));total=sum(loads.values());details={}
        for name,force in loads.items():
            if force<.001 or name not in self.supports:continue
            phases,matrices=self.supports[name];reason='native_family'
            if mode=='restricted' and name.startswith('shell_'):
                keep=np.sign(np.cos(phases))==sign
                if sign and np.any(keep):
                    # A contiguous sign branch is required; never reconnect two
                    # disconnected calibration intervals with the same sign.
                    indices=np.flatnonzero(keep)
                    if np.any(np.diff(indices)>1):
                        raise ValueError('Same-sign calibration branch is disconnected')
                    phases,matrices=phases[keep],matrices[keep];reason='shaft_lever_branch'
                else:reason='native_fallback_lever_singular_or_branch_missing'
            value,diag=interpolate(phases,matrices,shaft if mode=='shaft_only' else phase)
            gain+=force/total*value
            details[name]=dict(diag,load_N=float(force),load_fraction=float(force/total),
                selected_min_rad=float(phases[0]),selected_max_rad=float(phases[-1]),reason=reason,
                family_combined_roll_coefficient=float(lever*(value[1,3]+value[2,3])),
                family_combined_roll_rate_coefficient=float(lever*(value[1,12]+value[2,12])))
        gain[0]=ordinary_shaft_row
        return gain,dict(mode=mode,shaft_rad=float(shaft),actual_lever_cos=lever,
            actual_lever_sign=sign,families=details,
            combined_direct_roll_coefficient=float(lever*(gain[1,3]+gain[2,3])),
            combined_direct_roll_rate_coefficient=float(lever*(gain[1,12]+gain[2,12])))
