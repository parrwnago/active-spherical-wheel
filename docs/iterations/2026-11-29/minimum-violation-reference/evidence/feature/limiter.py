"""I102 modifies only original R's no-feasible-scalar fallback."""
from pathlib import Path
import importlib.util
import numpy as np
from spherical_wheel.reference_effort import ReferenceEffortLimiter
spec=importlib.util.spec_from_file_location('i102_minimax_pure',Path(__file__).with_name('minimax.py'))
mm=importlib.util.module_from_spec(spec);spec.loader.exec_module(mm)


class MinimumViolationLimiter(ReferenceEffortLimiter):
    def update(self,native_reference,gain_columns,native_command,bounds,time_s,dt_s):
        used,d=super().update(native_reference,gain_columns,native_command,bounds,time_s,dt_s)
        d.update(minimum_violation_fallback=False,minimax=None,fallback_bypassed_recovery=False,
                 fallback_recovery_rate_override=False)
        if d['feasible_scalar_exists']:return used,d
        alpha,certificate=mm.minimax_scale(d['zero_joint_reference_command'],d['native_reference_command'],bounds)
        r=np.asarray(native_reference,float);B=np.asarray(gain_columns,float);cap=np.asarray(bounds,float)
        used=r.copy() if alpha==1. else alpha*r
        projected=np.asarray(native_command,float).copy() if alpha==1. else d['zero_joint_reference_command']+B@used
        peak=float(np.max(abs(projected/cap)));nativepeak=float(np.max(abs(np.asarray(native_command)/cap)))
        if peak>nativepeak+1e-11:raise ArithmeticError('Minimax fallback cannot worsen native normalized request')
        recovery_ceiling=min(1.,d['previous_scale']+self.settings.recovery_rate_per_s*d['elapsed_s'])
        override=bool(alpha>recovery_ceiling+self.settings.feasibility_tolerance)
        self.scale=alpha
        d.update(scale=alpha,used_joint_reference_rad_s=used.copy(),projected_presync_command=projected,
            status='minimum_violation_infeasible_fallback',changed=not np.array_equal(used,r),
            projected_presync_feasible=bool(np.all(abs(projected)<=cap+self.settings.feasibility_tolerance)),feasible_scalar_exists=False,scale_interval=None,
            fallback_optimization_is_not_feasibility_certificate=True,
            minimum_violation_fallback=True,minimax=certificate,fallback_bypassed_recovery=True,
            fallback_recovery_rate_override=override,recovery_rate_override=override,
            minimum_violation_normalized_peak=peak,native_fallback_normalized_peak=nativepeak,
            actual_projected_within_box_tolerance=bool(np.all(abs(projected)<=cap+self.settings.feasibility_tolerance)),
            limitation='Original R reference/cache scope retained. No feasible scalar interval exists; minimax only reduces normalized request, physical clipping remains. Fallback objective has priority over scale recovery; no stability/acceleration guarantee.')
        return used,d
