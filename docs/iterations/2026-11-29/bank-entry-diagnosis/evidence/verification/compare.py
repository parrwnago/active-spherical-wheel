"""I110 independently reduced quantities versus closed primary audit outputs."""
from pathlib import Path
import argparse,hashlib,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];BASE=ROOT/'results/bank_entry_diagnosis_20261129';HERE=Path(__file__).resolve().parent
CASES=['flat_N','ramp_N','bank_N']
def bind(p):
 p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,v):
 with Path(p).open('x') as f:json.dump(v,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def load(p):
 with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}
def sources():return [Path(__file__),HERE/'definitions.json',BASE/'protocol/scope.json']
def inputs():
 p=[HERE/'completed_stage01/report.json',HERE/'completed_stage01/series.npz',HERE/'completed_stage01/artifact_manifest.json',BASE/'physics_audit/completed_stage01/report.json',BASE/'physics_audit/completed_stage01/artifact_manifest.json',BASE/'control_audit/completed_stage01/report.json',BASE/'control_audit/completed_stage01/series.npz']
 for case in CASES:p += [BASE/'physics_audit/completed_stage01'/case/'hold_signals.npz']
 return p
def register():
 out=HERE/'comparison_registered_stage01';out.mkdir(exist_ok=False)
 paths=sources()+inputs()
 receipt=dict(scope='Selected independently computed saved-data checks; no dynamics, no new performance gates. Sources and closed reports/arrays bound before numeric comparison.',tolerances=json.loads((HERE/'definitions.json').read_text())['comparison_tolerances'],files={str(p.relative_to(ROOT)):bind(p) for p in paths},checks=['control and completed-hold timing','MJC versus analytic COM positions and world velocities','all/admitted/native signed mean forces','5ms Newton closure, explicit opposite residual signs','pressure vectors and normalized-angle arccos versus atan2','actual/desired body-up and used normal vectors','root versus COM velocity relation'])
 for p in sources():q=out/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
 save(out/'registration.json',receipt)
 print(out/'registration.json')
def compare(output):
 regpath=HERE/'comparison_registered_stage01/registration.json';reg=json.loads(regpath.read_text())
 for name,value in reg['files'].items():assert bind(ROOT/name)==value,name
 output.mkdir(exist_ok=False);save(output/'registered_before_arrays.json',dict(registration=bind(regpath)))
 indep=load(HERE/'completed_stage01/series.npz');ctrl=load(BASE/'control_audit/completed_stage01/series.npz');tol=reg['tolerances'];reports={}
 for case in CASES:
  a={k.split('__',1)[1]:v for k,v in indep.items() if k.startswith(case+'__')};c={k.split('__',1)[1]:v for k,v in ctrl.items() if k.startswith(case+'__')};h=load(BASE/'physics_audit/completed_stage01'/case/'hold_signals.npz');checks={}
  def check(name,x,y,limit):
   x,y=np.asarray(x),np.asarray(y);assert x.shape==y.shape,(name,x.shape,y.shape)
   finite=np.isfinite(x)&np.isfinite(y);same_missing=np.array_equal(np.isfinite(x),np.isfinite(y));err=float(np.max(abs(x[finite]-y[finite]))) if finite.any() else 0.
   checks[name]=dict(max_absolute_difference=err,tolerance=limit,compared_scalar_values=int(finite.sum()),same_finite_mask=same_missing,passed=bool(same_missing and err<=limit))
  check('control_time',a['time_s'],c['time_s'],1e-10);check('completed_hold_time',a['hold_end_s'],h['time_s'],1e-10)
  for kind in ['position','velocity']:
   limit=tol['COM_velocity_abs_m_s'] if kind=='velocity' else tol['state_abs']
   check('COM_'+kind+'_before',a['COM_'+kind][:-1],h['COM_'+kind+'_before'],limit);check('COM_'+kind+'_after',a['COM_'+kind][1:],h['COM_'+kind+'_after'],limit)
  for name in ['all','admitted','native']:check('mean_signed_force_'+name,a['force_'+name+'_mean'],h['force_'+name],tol['force_abs_N'])
  check('pressure_weighted_vector',a['force_pressure_normal_mean'],h['pressure_normal_sum'],tol['force_abs_N'])
  check('required_COM_force',a['COM_required_force'],h['COM_required_force'],tol['force_abs_N'])
  for name in ['all','admitted']:check('closure_'+name+'_opposite_sign',a['residual_'+name],-h['closure_residual_'+name],tol['force_abs_N'])
  check('observer_interval_force',a['force_all_mean']-a['observer_interval_mean_force'],h['observer_mean_error'][:,:3],tol['force_abs_N'])
  check('root_minus_COM_velocity',a['root_minus_COM_velocity'][1:],h['root_relative_velocity_after'],tol['COM_velocity_abs_m_s'])
  check('used_normal',a['estimated_normal'],c['used_normal'],tol['state_abs']);check('actual_body_up',a['body_up'],c['actual_up'],tol['state_abs']);check('desired_body_up',a['target_up'],c['desired_up'],tol['state_abs'])
  check('body_target_angle_arccos_vs_atan2',a['body_to_target_deg'],c['body_vs_desired_deg'],tol['angle_abs_deg'])
  check('normal_pressure_angle_arccos_vs_atan2',a['normal_estimated_to_pressure_mean_deg'],h['controller_pressure_error_deg'],tol['angle_abs_deg'])
  reports[case]=dict(checks=checks,all_checks_pass=all(x['passed'] for x in checks.values()))
 report=dict(scope=reg['scope'],cases=reports,all_checks_pass=all(x['all_checks_pass'] for x in reports.values()),physics_episodes=0,residual_sign_qualification='Independent residual = momentum rate minus net force; physics primary residual = net force minus momentum rate. Comparison explicitly reverses the primary sign.',coverage='Selected cross-method checks only; four independent analytic contracts are a separate non-overlapping scope.')
 save(output/'report.json',report);save(output/'artifact_manifest.json',dict(files={p.name:bind(p) for p in output.iterdir() if p.is_file()}));print(json.dumps(report,indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--output',type=Path);a=p.parse_args()
 if a.register:register()
 else:compare(a.output)
