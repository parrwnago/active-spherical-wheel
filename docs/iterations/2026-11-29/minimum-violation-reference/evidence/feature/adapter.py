"""I102 composes exact old R adapter with a different infeasible fallback.

Actual joint-rate references and their native held/integration caches retain
old R's mutation scope. This is deliberately not the equivalent command-only
rewrite rejected in I101. Native gains, measured damping, geometry and FF stay.
"""
from pathlib import Path
import importlib.util
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent

def module(path,name):
 spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
original=module(ROOT/'results/gap_recovery_and_reference_20261128/reference/adapter.py','i102_private_original_R')
impl=module(HERE/'limiter.py','i102_new_fallback_limiter')
# Only this private module namespace is rebound; old R source and its separate
# runner imports remain byte-identical and use their original limiter class.
original.ReferenceEffortLimiter=impl.MinimumViolationLimiter


class FeatureAdapter(original.FeatureAdapter):
    def validate(self,info,xy,acceleration,d):
        result=super().validate(info,xy,acceleration,d)
        if not d['feasible_scalar_exists']:
            expected,proof=impl.mm.minimax_scale(d['zero_joint_reference_command'],d['native_reference_command'],d['physical_input_bounds'])
            assert d['minimum_violation_fallback'] and d['fallback_bypassed_recovery']
            assert d['scale']==expected and d['scale_interval'] is None
            assert d['fallback_optimization_is_not_feasibility_certificate']
            assert d['projected_presync_feasible']==bool(np.all(abs(np.asarray(d['projected_presync_command']))<=np.asarray(d['physical_input_bounds'])+1e-12))
            peak=np.max(abs(np.asarray(d['projected_presync_command'])/d['physical_input_bounds']))
            assert peak<=np.max(abs(np.asarray(d['native_presync_command'])/d['physical_input_bounds']))+1e-11
        else:
            assert not d['minimum_violation_fallback'] and d['minimax'] is None
        return dict(passed=True,scope='OriginalR actualjointreference/cache mutation retained; originalfeasibleinterval/recovery formulas; only infeasible fallback becomes normalizedpeakminimax. Finalsync/fade/clipping live, no feasible/stabilityclaim for fallback.')
