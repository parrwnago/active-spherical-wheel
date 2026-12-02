#!/usr/bin/env python3
"""Read-only independent audit of the final I-118 local Lyapunov figure."""
from pathlib import Path
import hashlib
import json
import numpy as np

root = Path.cwd()
base = root/'docs/iterations/2026-12-01/lyapunov-roa'
figure = base/'local_lyapunov_stage02'
output = Path(__file__).resolve().parent/'figure_audit.json'
assert not output.exists()
historical = root/'docs/iterations/2026-12-01/poster-control-analysis/controller'
raw = np.load(historical/'linear_models.npz', allow_pickle=False)
data = np.load(figure/'numeric_evidence.npz', allow_pickle=False)
report = json.loads((figure/'report.json').read_text())
reference = json.loads((base/'review/report.json').read_text())
P, T, Ac, Bc, Kc = (raw['point_34_'+name] for name in ('P','T','Ac','Bc','Kc'))
for name, value in [('P',P),('T',T),('Kc',Kc)]:
    assert np.array_equal(data[name],value), name
S = np.array([.15,.15,.005,.15,.15,.5,1.,1.,1.,1.,1.,.1,1.,1.,1.,10.,10.,10.])
E = np.eye(18)[:,[3,12]] * np.pi/180
W = T.T @ (E/S[:,None])
H = W.T @ P @ W
assert np.max(abs(H-data['H_degrees'])) < 1e-12
assert np.max(abs(H-np.array(reference['section_H_degree_coordinates']))) < 1e-12
F = Ac-Bc@Kc
Q = np.diag([2.,2.,1.,30.,30.,.01,.001,.001,.001,2.,2.,.1,4.,4.,.05,.01,.01,.01])
Qc = T.T@Q@T
R = np.diag([.3,.3,.3,1.,1.])
states = data['reduced_state']
initial = data['initial_roll_and_rate']
physical_initial = (states[:,0]@T.T)*S
assert np.max(abs(physical_initial-initial@E.T)) < 1e-12
assert np.max(abs(states[:,1:]-states[:,:-1]@F.T)) < 1e-12
values = np.einsum('bni,ij,bnj->bn',states,P,states)
assert np.max(abs(values-data['V'])) < 1e-12
commands = -states@Kc.T
cost = np.einsum('bni,ij,bnj->bn',states[:,:-1],Qc,states[:,:-1])
cost += np.einsum('bni,ij,bnj->bn',commands[:,:-1],R,commands[:,:-1])
assert np.max(abs(cost-data['stage_cost'])) < 1e-12
steps = np.diff(values,axis=1)+cost
total = values[:,0]-cost.sum(axis=1)-values[:,-1]
assert np.max(abs(steps)) < 1e-10
assert np.max(abs(total)) < 1e-9
assert np.max(np.diff(values,axis=1)) < 0
boundary = data['section_boundary']
boundary_level = np.einsum('ni,ij,nj->n',boundary,H,boundary)
rho = reference['invariant_full_reduced_sublevel']
assert np.max(abs(boundary_level-rho)) < 1e-12
den = np.einsum('ij,ji->i',Kc,np.linalg.solve(P,Kc.T))
assert np.max(np.sqrt(rho*den)) <= 1+1e-12
manifest = json.loads((figure/'artifact_manifest.json').read_text())
for row in manifest['files']:
    path=root/row['path']
    assert path.stat().st_size==row['bytes']
    assert hashlib.sha256(path.read_bytes()).hexdigest()==row['sha256']
assert (root/'scripts/plot-lyapunov-roa.py').read_bytes()==(figure/'executed_plot-lyapunov-roa.py').read_bytes()
result=dict(iteration='I-118',status='pass',new_simulator_episodes=0,
    figure_stage=str(figure.relative_to(root)),artifact_hashes_checked=len(manifest['files']),
    initial_physical_section_max_error=float(np.max(abs(physical_initial-initial@E.T))),
    section_matrix_max_difference=float(np.max(abs(H-data['H_degrees']))),
    boundary_level_max_error=float(np.max(abs(boundary_level-rho))),
    maximum_discrete_value_increment=float(np.max(np.diff(values,axis=1))),
    maximum_absolute_step_cost_identity_error=float(np.max(abs(steps))),
    maximum_absolute_total_cost_identity_error=float(np.max(abs(total))),
    parent_readme_math_review='pass',figure_visual_review='Final stage02 readable; stage01 overlap retained separately.',
    scope='Independent reductions of the same four stored reduced-linear recurrences; not extra physical trials or a full repository test suite.',
    executed_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
output.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
