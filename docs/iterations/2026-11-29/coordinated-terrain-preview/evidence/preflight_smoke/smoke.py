"""One native N/C/P command at sealed I109 initial measured state; never step."""
from contextlib import ExitStack, nullcontext
from pathlib import Path
from unittest.mock import patch
import argparse, copy, hashlib, importlib.util, json, shutil, sys, traceback
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
I109=ROOT/'results/simple_terrain_handoff_20261129';OLD=I109/'campaign/bank_N'

def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);sys.modules[name]=m;spec.loader.exec_module(m);return m

def digest(path):
    p=Path(path);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())

def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(tuple,list)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,Path):return str(v)
    if isinstance(v,float) and not np.isfinite(v):return None
    return v

def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(clean(value),indent=2,sort_keys=True,allow_nan=False)+'\n')

def register():
    out=HERE/'registered_stage01';out.mkdir(exist_ok=False)
    sources=[HERE/'smoke.py',ROOT/'config/model.yaml',*sorted((ROOT/'src/spherical_wheel').rglob('*.py')),
             *sorted((BASE/'feature').glob('*.py')),*sorted((BASE/'feature').glob('*.json')),*sorted((BASE/'feature').glob('*.md')),
             I109/'fixture/terrain_route.py',I109/'fixture/settings.json']
    files={str(p.relative_to(ROOT)):digest(p) for p in sources}
    inputs={str(p.relative_to(ROOT)):digest(p) for p in [OLD/'precision.npz',OLD/'workspace/mirror/model_config.json',
        OLD/'workspace/flat/control_schedule.npz',I109/'protocol/frozen_stage01/protocol.json',ROOT/'generated/offroad/flat/control_schedule.npz']}
    executed=json.loads((I109/'protocol/frozen_stage01/protocol.json').read_text())
    for name,b in files.items():
        if name in executed['source_sha256']:assert b['sha256']==executed['source_sha256'][name],name
        dst=out/'source'/name;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/name,dst)
    write(out/'registration.json',dict(scope='Recorded-initial-context integration only, not independent design/gain verification; source/input bound before first NPZ payload read. Exactly one N/C/P command, no advance and no after_step.',
        initial_seed='qpos/qvel/time/previousinput/equilibrium_command/ordinary shaft-row gain and nominal joints from sealed I109 bank_N row0; ordinary eq quaternion uses initial measured quaternion because approach is exactly flat/yaw0.',
        source=files,inputs=inputs,command_tolerance=1e-12,forbidden=['mujoco.mj_step','Plant.step','GazeboPlant','find_equilibrium','design_lqr','GazeboWorkspace.plant']))
    print(json.dumps(dict(registered=str(out/'registration.json'),source_count=len(files),input_count=len(inputs),payload_read=False)))

def forbidden(*args,**kwargs):raise AssertionError('No physics/design recomputation/world allowed in initial-context smoke')

def run():
    registration=HERE/'registered_stage01/registration.json';r=json.loads(registration.read_text())
    for group in ('source','inputs'):
        for name,expected in r[group].items():assert digest(ROOT/name)==expected,name
    out=HERE/'completed_stage01';out.mkdir(exist_ok=False)
    import mujoco
    from spherical_wheel.sim import Plant
    import spherical_wheel.offroad_control as oc
    import spherical_wheel.gazebo.experiments as gx
    fixture=module(I109/'fixture/terrain_route.py','i111_smoke_fixture');impl=module(BASE/'feature/adapter.py','i111_smoke_adapter');provider_module=module(BASE/'feature/ideal_provider.py','i111_smoke_provider')
    # First numeric payload read happens only after all registered hashes above match.
    with np.load(OLD/'precision.npz',allow_pickle=False) as z:p={k:z[k][0].copy() for k in z.files}
    ordinary=dict(phase=-1.,equilibrium=dict(qpos=p['exact_qpos'].copy(),qvel=np.zeros(9),u=p['exact_equilibrium_command'].copy()),design=dict(K=p['exact_feedback_gain'].copy()))
    ordinary['equilibrium']['qpos'][7]=-1.
    initial=dict(qpos=p['exact_qpos'],qvel=p['exact_qvel'],time_s=p['time_s'],previous_applied=p['exact_previous_applied'],
        ordinary=ordinary,nominal_joints=p['exact_nominal_joints_before'],source_note=r['initial_seed'])
    write(out/'recorded_seed.json',initial)
    answers={};diags={};checks={}
    with ExitStack() as guards:
        for obj,name in [(mujoco,'mj_step'),(Plant,'step'),(gx,'GazeboPlant'),(gx.GazeboWorkspace,'plant'),(oc,'find_equilibrium'),(oc,'design_lqr')]:guards.enter_context(patch.object(obj,name,forbidden))
        workspace=gx.GazeboWorkspace(directory=out/'workspace',seed_cache=OLD/'workspace/flat/control_schedule.npz')
        assert workspace.design.metadata['cache_loaded']
        assert digest(workspace.cache_path)==digest(OLD/'workspace/flat/control_schedule.npz')
        workspace.design._local[-1.]=copy.deepcopy(ordinary)
        mirror=workspace.mirror();mirror.bounds[:]=[1.5,.6,.6,.6,.6];mirror.config=copy.deepcopy(mirror.config);mirror.config['actuation']['belt_speed_limit_m_s']=.6
        for variant in ('N','C','P'):
            mirror.set_state(p['exact_qpos'],p['exact_qvel'],float(p['time_s']),p['exact_previous_applied'])
            assert mirror.data.ncon==0 and mirror.terrain is None and mirror.ground is None
            controller=oc.OffroadController(mirror,workspace.design,oc.OffroadParams(mode='hardware',rolling_allocation='least_squares',track_contact_point=False),phase=-1.,record_diagnostics=True)
            controller.nominal_joints=p['exact_nominal_joints_before'].copy()
            provider=provider_module.IdealTerrainProvider(fixture.make_terrain('bank'),fixture.make_route()) if variant=='P' else None
            adapter=None if variant=='N' else impl.FeatureAdapter(controller,variant,provider)
            xy=p['exact_reference_xy'];vel=p['exact_reference_velocity_m_s'];acc=p['exact_reference_acceleration_m_s2']
            with nullcontext() if adapter is None else adapter.command_context(vel):applied,info=controller.command(xy,vel,acc)
            if adapter:
                applied,info,diag=adapter.finish(applied,info);validation=adapter.validate(info,xy,acc,diag);assert validation['numerical_coordination_valid'];diags[variant]=diag
            answers[variant]=dict(applied=applied.copy(),requested=info['requested'].copy(),reference_qpos=info['reference_qpos'].copy(),reference_qvel=info['reference_qvel'].copy(),reference_quat=info['reference_quat'].copy(),feedback_gain=info['feedback_gain'].copy(),error=info['error'].copy(),rolling_feedforward=info['rolling_feedforward'].copy(),support_command=info['support_command'].copy(),observer_wrench=np.r_[controller.observer.wrench()],held=copy.deepcopy(controller._held),used_vref=controller._vref.copy(),validation=None if adapter is None else validation)
            assert float(mirror.data.time)==float(p['time_s'])
            np.testing.assert_array_equal(mirror.data.qpos,p['exact_qpos']);np.testing.assert_array_equal(mirror.data.qvel,p['exact_qvel']);np.testing.assert_array_equal(mirror.last_input,p['exact_previous_applied'])
        for key in ('applied','requested','reference_qpos','reference_qvel','reference_quat','feedback_gain','rolling_feedforward','support_command','error'):
            recorded='exact_'+key
            if recorded in p:
                error=float(np.max(np.abs(answers['N'][key]-p[recorded])))
                checks['native_vs_recorded_'+key]=dict(max_abs_error=error,passed=error<=1e-12,exact=np.array_equal(answers['N'][key],p[recorded]));assert error<=1e-12,(key,error)
            np.testing.assert_array_equal(answers['C'][key],answers['P'][key])
        assert diags['P']['reference_generator']['preview_contrast_norm_rad']==0.
        assert diags['C']['original_locator_calls']==diags['P']['original_locator_calls']==1
        assert diags['C']['original_feedback_calls']==diags['P']['original_feedback_calls']==1
        assert len(diags['C']['current_inferred_records'])>0
    write(out/'commands.json',answers);write(out/'candidate_sidecars.json',diags)
    for group in ('source','inputs'):
        for name,expected in r[group].items():assert digest(ROOT/name)==expected,name
    write(out/'report.json',dict(passed=True,scope=r['scope'],initial_seed_provenance=str(out/'recorded_seed.json'),command_count=3,simulator_steps=0,no_after_step=True,all_forbidden_entrypoints_guarded=True,
        checks=checks,C_P_zero_contrast_exact=True,real_native_hooks_and_current_records_validated=True,no_independent_design_gain_validation=True,
        versions=dict(python=sys.version,mujoco=mujoco.__version__,numpy=np.__version__),unchanged_registered_sources_inputs=True,registration_sha256=digest(registration)['sha256']))
    print(json.dumps(dict(passed=True,report=str(out/'report.json'),simulator_steps=0)))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['register','run']);a=parser.parse_args()
    if a.action=='register':register()
    else:
        try:run()
        except BaseException:
            write(HERE/'completed_stage01/failure.json',dict(traceback=traceback.format_exc()));raise
