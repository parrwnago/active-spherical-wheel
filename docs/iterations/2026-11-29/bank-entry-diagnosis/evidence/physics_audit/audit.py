"""I110 saved-state force/COM/wrench audit; never starts or steps a simulator."""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import importlib.util
import json
import shutil
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
I109=ROOT/'results/simple_terrain_handoff_20261129'
SCOPE=HERE.parent/'protocol/scope.json';DEFS=HERE/'definitions.json'
I86=ROOT/'results/baseline_recovery_trace_20261128/analysis/core.py'
I81=ROOT/'results/slope_response_trace_20261128/analysis/core.py'


def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec)
    sys.modules[name]=m;spec.loader.exec_module(m);return m


old=module(I86,'_i110_i86_com_helpers');kin=old.legacy
from spherical_wheel.contact_sensing import intrinsic_normal


def bind(path):
    p=Path(path);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def clean(v):
    if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
    if isinstance(v,(list,tuple)):return [clean(x) for x in v]
    if isinstance(v,np.ndarray):return clean(v.tolist())
    if isinstance(v,np.generic):return clean(v.item())
    if isinstance(v,float) and not np.isfinite(v):return None
    return v


def save(path,value):
    with Path(path).open('x') as f:json.dump(clean(value),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')


def paths(case):
    base=I109/'campaign'/case
    return dict(precision=base/'precision.npz',substeps=base/'substeps.npz',
        model=base/'workspace/gazebo/mirror/model.xml',outcome=base/'outcome.json',
        capture=base/'capture_receipt.json',runtime=base/'runtime_before_physics.json',
        ground=base/'ground_verification_before_episode.json')


def register():
    out=HERE/'registered_stage02';out.mkdir(exist_ok=False)
    definitions=json.loads(DEFS.read_text());scope=json.loads(SCOPE.read_text())
    assert definitions['cases']==scope['cases'] and definitions['windows_s']==scope['windows_s']
    seal_path=I109/'campaign/outputs_sealed.json'
    assert bind(seal_path)==scope['old_campaign_seal']
    for name,value in scope['bound_inputs'].items():assert bind(ROOT/name)==value,name
    sources=[Path(__file__),HERE/'test_audit.py',I86,I81,
             ROOT/'src/spherical_wheel/contact_sensing.py']
    inputs=[DEFS,SCOPE,HERE/'schema_inspection_stage01.json',I109/'campaign/outputs_sealed.json',
            I109/'protocol/frozen_stage01/protocol.json']
    for case in definitions['cases']:inputs+=list(paths(case).values())
    sealed=json.loads(seal_path.read_text())['files']
    for p in inputs:
        if (I109/'campaign') in p.parents and p!=seal_path:
            assert bind(p)==sealed[str(p.relative_to(I109/'campaign'))],str(p)
    registration=dict(iteration='I-110 physics audit',utc=datetime.now(timezone.utc).isoformat(),
        sources={str(p.relative_to(ROOT)):bind(p) for p in sources},
        inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},definitions=definitions,
        outcomes_known=scope['outcomes_known'],numeric_payloads_opened=False,
        scope='Read-only saved-state arithmetic and kinematics; no controller/observer/physics replay. Synthetic contracts precede registered numeric reduction.')
    for p in sources:
        q=out/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
    save(out/'registration.json',registration)
    print(json.dumps(dict(registration=bind(out/'registration.json'),source_count=len(sources),input_count=len(inputs),numeric_payloads_opened=False)))


def checked_registration():
    p=HERE/'registered_stage02/registration.json';r=json.loads(p.read_text())
    for group in ('sources','inputs'):
        for name,value in r[group].items():assert bind(ROOT/name)==value,name
    return p,r


def load(path):
    with np.load(path,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}


def unit(v):
    a=np.asarray(v,float);length=np.linalg.norm(a,axis=-1)
    result=np.full_like(a,np.nan);valid=length>1e-12
    result[valid]=a[valid]/length[valid,None]
    return result


def angles(a,b):
    a,b=unit(a),unit(b)
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=-1),np.sum(a*b,axis=-1)))


def intrinsic_many(force,moment,radius):
    out=np.full_like(force,np.nan)
    for i,(f,m) in enumerate(zip(force,moment)):
        n=intrinsic_normal(f,m,radius)
        if n is not None:out[i]=n
    return out


def stats(value):
    x=np.asarray(value,float)
    valid=np.isfinite(x) if x.ndim==1 else np.isfinite(x).all(axis=-1)
    a=x[valid]
    if not len(a):return dict(valid_rows=0)
    if x.ndim==1:return dict(valid_rows=len(a),minimum=a.min(),maximum=a.max(),mean=a.mean(),rms=np.sqrt(np.mean(a*a)))
    n=np.linalg.norm(a,axis=-1)
    return dict(valid_rows=len(a),component_mean=a.mean(axis=0),norm_rms=np.sqrt(np.mean(n*n)),norm_max=n.max())


def completed_mask(time,lo,hi):
    return (time>lo+1e-9)&(time<=hi+1e-9)


def force_reduce(rows,pre_root,post_root):
    x=np.asarray(rows,float).reshape(-1,16);tag=x[:,0].astype(int)
    assert np.array_equal(tag,x[:,0]) and np.all((tag>=0)&(tag<=6))
    f=x[:,7:10];normal=x[:,4:7];fn=np.sum(f*normal,axis=1)
    admitted=x[:,12]>=.5;native=admitted&((x[:,10]>0)|(fn>0));positive=admitted&(fn>1e-9)
    r={name:f[mask].sum(axis=0) for name,mask in [('all',np.ones(len(x),bool)),('admitted',admitted),('native',native),('rejected',~admitted)]}
    r.update(by_tag=np.array([f[admitted&(tag==j)].sum(axis=0) for j in range(7)]),
        normal_by_tag=np.array([(fn[:,None]*normal)[admitted&(tag==j)].sum(axis=0) for j in range(7)]),
        pressure_by_tag=np.array([fn[positive&(tag==j)].sum() for j in range(7)]),
        pressure_normal_sum=(fn[positive,None]*normal[positive]).sum(axis=0),
        radial_normal_sum=(fn[positive,None]*(pre_root-x[positive,1:4])).sum(axis=0),
        moment_pre=np.cross(x[:,1:4]-pre_root,f).sum(axis=0),
        moment_post=np.cross(x[:,1:4]-post_root,f).sum(axis=0),
        zero_normal_tangent_rows=int(np.count_nonzero(admitted&(abs(fn)<=1e-9)&(np.linalg.norm(f-fn[:,None]*normal,axis=1)>1e-9))))
    r['pressure_by_family']=np.array([r['pressure_by_tag'][0]+r['pressure_by_tag'][4],r['pressure_by_tag'][1]+r['pressure_by_tag'][5],r['pressure_by_tag'][2],r['pressure_by_tag'][3]])
    return r


def reduce(case,d):
    ps=paths(case);p=load(ps['precision']);trace=load(ps['substeps'])
    old.validate_trace(trace,p,dict(expected_substeps=d['expected_solves'],physics_dt_s=d['physics_dt_s'],control_dt_s=d['control_dt_s'],trace_window_s=d['windows_s']['whole']))
    props,gravity=old.model_properties(ps['model']);mass=sum(x['mass'] for x in props.values())
    assert mass>0 and np.isfinite(mass) and all(x['mass']>0 and np.isfinite(x['inertial_pos']).all() for x in props.values())
    result={key:[] for key in ['force_all','force_admitted','force_native','force_rejected','force_by_tag','normal_by_tag','moment_pre','moment_post','pressure_by_tag','pressure_by_family','pressure_normal_sum','radial_normal_sum','COM_position_before','COM_position_after','COM_velocity_before','COM_velocity_after','root_position_before','root_position_after','root_velocity_before','root_velocity_after']}
    zero=0
    for j in range(len(trace['time_s'])):
        qb,vb=kin.bridge_qv(trace['bridge_state_before'][j]);qa,va=kin.bridge_qv(trace['bridge_state'][j])
        cb,cvb=kin.com_state(qb,vb,props);ca,cva=kin.com_state(qa,va,props)
        rows=trace['contact_rows'][trace['contact_offsets'][j]:trace['contact_offsets'][j+1]]
        f=force_reduce(rows,qb[:3],qa[:3]);zero+=f['zero_normal_tangent_rows']
        for key in ['all','admitted','native','rejected','by_tag']:result['force_'+key].append(f[key])
        for key in ['normal_by_tag','moment_pre','moment_post','pressure_by_tag','pressure_by_family','pressure_normal_sum','radial_normal_sum']:result[key].append(f[key])
        for key,value in [('COM_position_before',cb),('COM_position_after',ca),('COM_velocity_before',cvb),('COM_velocity_after',cva),('root_position_before',qb[:3]),('root_position_after',qa[:3]),('root_velocity_before',vb[:3]),('root_velocity_after',va[:3])]:result[key].append(value)
    a={k:np.asarray(v) for k,v in result.items()};a['time_s']=trace['time_s'];a['control_start_s']=trace['control_start_time_s'];a['held_input']=trace['held_input'];a['disturbance_world']=trace['disturbance_world']
    for key in ['all','admitted','native']:
        a['net_force_'+key],a['COM_required_force'],a['closure_residual_'+key]=old.sampled_balance(a['force_'+key],trace['disturbance_world'],gravity,mass,a['COM_velocity_before'],a['COM_velocity_after'],d['physics_dt_s'])
    for side in ['before','after']:
        for kind in ['position','velocity']:a['root_relative_'+kind+'_'+side]=a['root_'+kind+'_'+side]-a['COM_'+kind+'_'+side]
    a['pressure_normal']=unit(a['pressure_normal_sum']);a['radial_normal']=unit(a['radial_normal_sum'])
    a['instant_intrinsic_normal']=intrinsic_many(a['force_all'],a['moment_pre'],d['radius_m'])
    a['instant_intrinsic_pressure_error_deg']=angles(a['instant_intrinsic_normal'],a['pressure_normal'])
    n=d['expected_holds'];h=dict(time_s=a['time_s'][4::5],row_index=np.arange(1,n+1))
    for key in ['force_all','force_admitted','force_native','force_rejected','force_by_tag','normal_by_tag','moment_pre','moment_post','pressure_by_tag','pressure_by_family','pressure_normal_sum','radial_normal_sum','net_force_all','net_force_admitted','COM_required_force','closure_residual_all','closure_residual_admitted']:
        h[key]=a[key].reshape(n,5,*a[key].shape[1:]).mean(axis=1)
    for key in ['COM_position','COM_velocity','root_position','root_velocity','root_relative_position','root_relative_velocity']:
        h[key+'_before']=a[key+'_before'][::5];h[key+'_after']=a[key+'_after'][4::5]
    h['pressure_normal']=unit(h['pressure_normal_sum']);h['radial_normal']=unit(h['radial_normal_sum'])
    h['mean_intrinsic_normal']=intrinsic_many(h['force_all'],h['moment_pre'],d['radius_m'])
    h['observer_mean_wrench']=p['exact_observer_interval_mean'][1:,:6]
    h['observer_filtered_wrench']=p['exact_observer_wrench'][1:]
    h['controller_normal']=p['exact_estimated_normal'][1:]
    h['external_wrench']=np.c_[h['force_all'],h['moment_pre']]+trace['disturbance_world'].reshape(n,5,6).mean(axis=1)
    h['observer_mean_error']=h['external_wrench']-h['observer_mean_wrench']
    h['observer_mean_moment_post_error']=h['moment_post']+trace['disturbance_world'].reshape(n,5,6).mean(axis=1)[:,3:6]-h['observer_mean_wrench'][:,3:6]
    physical_filter=p['exact_observer_wrench'][0].copy();filtered=[]
    for value in h['external_wrench']:
        physical_filter=kin.filter_step(physical_filter,value,d['observer_cutoff_rad_s'],d['control_dt_s']);filtered.append(physical_filter.copy())
    h['physical_filtered_wrench']=np.asarray(filtered)
    h['observer_filtered_error']=h['physical_filtered_wrench']-h['observer_filtered_wrench']
    h['physical_filtered_intrinsic_normal']=intrinsic_many(h['physical_filtered_wrench'][:,:3],h['physical_filtered_wrench'][:,3:6],d['radius_m'])
    h['observer_intrinsic_normal']=intrinsic_many(h['observer_filtered_wrench'][:,:3],h['observer_filtered_wrench'][:,3:6],d['radius_m'])
    for name,x,y in [('mean_intrinsic_pressure',h['mean_intrinsic_normal'],h['pressure_normal']),('filtered_physical_observer',h['physical_filtered_intrinsic_normal'],h['observer_intrinsic_normal']),('controller_pressure',h['controller_normal'],h['pressure_normal']),('controller_observer_intrinsic',h['controller_normal'],h['observer_intrinsic_normal']),('radial_pressure',h['radial_normal'],h['pressure_normal'])]:h[name+'_error_deg']=angles(x,y)
    definitions=dict(d['windows_s']);definitions.update({f'focus_bin_{lo}_{hi}':[lo,hi] for lo,hi in d['focus_bins_s']})
    summaries={}
    for name,(lo,hi) in definitions.items():
        mask=completed_mask(a['time_s'],lo,hi);hm=completed_mask(h['time_s'],lo,hi);ids=np.flatnonzero(mask)
        assert len(ids)==round((hi-lo)/d['physics_dt_s']) and hm.sum()==round((hi-lo)/d['control_dt_s'])
        start,end=ids[0],ids[-1]
        delta=lambda key:a[key+'_after'][end]-a[key+'_before'][start]
        summary=dict(solves=len(ids),holds=int(hm.sum()),closure_all=stats(a['closure_residual_all'][mask]),closure_admitted=stats(a['closure_residual_admitted'][mask]),closure_native_mask=stats(a['closure_residual_native'][mask]),
            contact_sampled_impulse_world_Ns=a['force_all'][mask].sum(axis=0)*d['physics_dt_s'],gravity_sampled_impulse_world_Ns=mass*gravity*(hi-lo),net_sampled_impulse_world_Ns=a['net_force_all'][mask].sum(axis=0)*d['physics_dt_s'],COM_momentum_change_world_Ns=mass*delta('COM_velocity'),sampled_impulse_residual_world_Ns=a['net_force_all'][mask].sum(axis=0)*d['physics_dt_s']-mass*delta('COM_velocity'),
            root_velocity_change_m_s=delta('root_velocity'),COM_velocity_change_m_s=delta('COM_velocity'),root_relative_velocity_change_m_s=delta('root_relative_velocity'),signed_velocity_identity_residual_m_s=delta('root_velocity')-delta('COM_velocity')-delta('root_relative_velocity'),
            root_displacement_m=delta('root_position'),COM_displacement_m=delta('COM_position'),root_relative_displacement_m=delta('root_relative_position'),
            force_by_tag_sampled_impulse_world_Ns=a['force_by_tag'][mask].sum(axis=0)*d['physics_dt_s'],normal_by_tag_sampled_impulse_world_Ns=a['normal_by_tag'][mask].sum(axis=0)*d['physics_dt_s'],
            observer_mean_force_error_N=stats(h['observer_mean_error'][hm,:3]),observer_mean_moment_error_Nm=stats(h['observer_mean_error'][hm,3:6]),observer_mean_moment_postroot_sensitivity_error_Nm=stats(h['observer_mean_moment_post_error'][hm]),observer_filtered_force_error_N=stats(h['observer_filtered_error'][hm,:3]),observer_filtered_moment_error_Nm=stats(h['observer_filtered_error'][hm,3:6]),
            pressure_family_mean_N=a['pressure_by_family'][mask].mean(axis=0),pressure_tag_mean_N=a['pressure_by_tag'][mask].mean(axis=0),
            no_positive_pressure_s=float(np.count_nonzero(a['pressure_by_family'][mask].sum(axis=1)<=1e-9)*d['physics_dt_s']))
        summary['closure_sampling']='closure_all/admitted/native_mask above are1ms; explicit5ms fields below use complete-hold means. All residual signs are net-minus-momentum-rate.'
        summary['closure_all_5ms_N']=stats(h['closure_residual_all'][hm])
        summary['closure_admitted_5ms_N']=stats(h['closure_residual_admitted'][hm])
        for key in [k for k in h if k.endswith('_error_deg')]:summary[key]=stats(h[key][hm])
        summary['instant_intrinsic_pressure_error_deg']=stats(a['instant_intrinsic_pressure_error_deg'][mask])
        summaries[name]=summary
    focus=completed_mask(p['time_s'],5.-1e-8,13.)
    eligible=np.flatnonzero(focus);good=(abs(p['exact_qpos'][:,1])>=.002)&focus
    starts=[i for i in eligible if i+10<len(good) and np.all(good[i:i+11])]
    vy=p['exact_qvel'][eligible,1];negative=int(eligible[np.argmin(vy)]) if vy.min()<0 else None
    selected={'fixed_bank_peak_common_clock':8.72,'first_2mm_sustained':None if not starts else float(p['time_s'][starts[0]]),'negative_vY_peak':None if negative is None else float(p['time_s'][negative])}
    anchor=int(np.argmin(abs(a['time_s']-5.)));assert abs(a['time_s'][anchor]-5.)<1e-8
    selections={}
    for name,clock in selected.items():
        if clock is None:selections[name]=dict(observed=False);continue
        i=int(np.argmin(abs(a['time_s']-clock)));assert abs(a['time_s'][i]-clock)<1e-8
        root_delta=a['root_position_after'][i]-a['root_position_after'][anchor]
        com_delta=a['COM_position_after'][i]-a['COM_position_after'][anchor]
        relative_delta=a['root_relative_position_after'][i]-a['root_relative_position_after'][anchor]
        selections[name]=dict(observed=True,time_s=clock,baseline_s=5.,root_displacement_world_m=root_delta,COM_displacement_world_m=com_delta,root_relative_displacement_world_m=relative_delta,signed_displacement_identity_residual_m=root_delta-com_delta-relative_delta,root_velocity_world_m_s=a['root_velocity_after'][i],COM_velocity_world_m_s=a['COM_velocity_after'][i],root_relative_velocity_world_m_s=a['root_relative_velocity_after'][i])
    first_focus=int(np.argmin(abs(p['time_s']-5.)))
    return a,h,dict(case=case,total_mass_kg=mass,gravity_m_s2=gravity,validated_COM_model=True,zero_normal_nonzero_tangent_rows=zero,windows=summaries,selected_rows=selections,onset_2mm_already_above_at_5s=bool(abs(p['exact_qpos'][first_focus,1])>=.002),
        qualifications=['COM/root relative terms are signed kinematic identities, not motor/terrain cause percentages.','All/admitted/native force closures are separate; sampled forces are not exact exported solver impulses.','Observer comparison uses completed five-solve means and next control row; controller normal is not replayed.'])


def plot(case,a,h,out):
    fig,axes=plt.subplots(5,1,figsize=(12,14),sharex=True)
    axes[0].plot(a['time_s'],a['root_position_after'][:,1]*1000,label='Wheel centre Y')
    axes[0].plot(a['time_s'],(a['COM_position_after'][:,1]-a['COM_position_before'][0,1])*1000,label='COM Y displacement')
    axes[0].plot(a['time_s'],(a['root_relative_position_after'][:,1]-a['root_relative_position_before'][0,1])*1000,label='Relative Y displacement')
    for key,label in [('root_velocity_after','Wheel centre'),('COM_velocity_after','COM'),('root_relative_velocity_after','Relative')]:axes[1].plot(a['time_s'],a[key][:,1]*1000,label=label)
    axes[2].plot(h['time_s'],h['force_all'][:,1],label='Mean contact Y')
    axes[2].plot(h['time_s'],h['COM_required_force'][:,1],label='COM momentum rate Y')
    for key,label in [('pressure_normal','Pressure facet'),('mean_intrinsic_normal','Mean intrinsic'),('observer_intrinsic_normal','Observer intrinsic'),('controller_normal','Controller filtered')]:axes[3].plot(h['time_s'],np.degrees(np.arctan2(h[key][:,1],h[key][:,2])),label=label)
    for j,label in enumerate(['Shell A + rim','Shell B + rim','Belt A','Belt B']):axes[4].plot(h['time_s'],h['pressure_by_family'][:,j],label=label)
    for ax,label in zip(axes,['Y displacement (mm)','Y velocity (mm/s)','Y force (N)','Normal YZ angle (deg)','Mean pressure (N)']):ax.set_ylabel(label);ax.set_xlim(5,13);ax.grid(alpha=.2);ax.legend(loc='upper left',ncol=2)
    axes[-1].set_xlabel('Recorded physical time (s); force/normal rows are completed holds')
    fig.suptitle(case+': saved Gazebo/DART bank-entry diagnostic, no causal partition')
    fig.tight_layout();fig.savefig(out/'focus.png',dpi=140);fig.savefig(out/'focus.pdf');plt.close(fig)


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--register',action='store_true');ap.add_argument('--output',type=Path)
    args=ap.parse_args()
    if args.register:register();return
    if args.output is None:raise ValueError('Fresh --output required')
    registration,r=checked_registration();args.output.mkdir(parents=True,exist_ok=False)
    save(args.output/'registered_before_arrays.json',dict(registration=bind(registration),scope='Numeric payloads opened only after source/input freeze and root GO.'))
    report=dict(iteration='I-110 physics audit',definitions=r['definitions'],cases={},new_physical_episodes=0,new_acceptance_gates=0)
    for case in r['definitions']['cases']:
        a,h,summary=reduce(case,r['definitions']);out=args.output/case;out.mkdir()
        np.savez_compressed(out/'substep_signals.npz',**a);np.savez_compressed(out/'hold_signals.npz',**h)
        plot(case,a,h,out);report['cases'][case]=summary;print(json.dumps(dict(case=case,reduction_completed=True)),flush=True)
    checked_registration();save(args.output/'report.json',report)
    save(args.output/'artifact_manifest.json',{str(p.relative_to(args.output)):bind(p) for p in args.output.rglob('*') if p.is_file()})


if __name__=='__main__':main()
