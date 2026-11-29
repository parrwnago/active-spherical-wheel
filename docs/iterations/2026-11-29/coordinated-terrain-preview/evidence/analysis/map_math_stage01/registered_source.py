"""Later posthoc I111 shaper-input/query-clock integrity supplement, no physics.

The frozen independent verifier already compares nominal XY, analytic bank
normals, terrain-only tilt difference and its2deg cap. This supplement verifies
only the remaining raw shaper-input projection and map query-clock metadata.
"""
from pathlib import Path
import argparse,hashlib,json,shutil,traceback
import numpy as np
HERE=Path(__file__).resolve().parent;BASE=HERE.parent;ROOT=BASE.parents[1]
OUT=HERE/'map_math_stage01';REG=OUT/'registered_before_payload.json'
TOLERANCE=1e-12
EXISTING_CHECKS=['P_nominal_current_station','P_nominal_future_station','P_current_analytic_bank_normal','P_future_analytic_bank_normal','P_map_tilt_difference_raw','P_map_tilt_difference_bounded']

def bind(path):
    p=Path(path);h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return dict(bytes=p.stat().st_size,sha256=h.hexdigest())

def write(path,value):
    with path.open('x') as f:json.dump(value,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')

def register():
    OUT.mkdir(exist_ok=False)
    inputs=[BASE/'protocol/frozen_stage01/protocol.json',BASE/'feature/settings.json',BASE/'verification/verify.py',BASE/'verification/registered_stage01/registration.json']
    for arm in ('C','P'):inputs.extend([BASE/f'campaign/bank_{arm}/feature_rows.jsonl',BASE/f'campaign/bank_{arm}/outcome.json'])
    sources={str(Path(__file__).relative_to(ROOT)):bind(Path(__file__))}
    values={str(p.relative_to(ROOT)):bind(p) for p in inputs}
    shutil.copy2(Path(__file__),OUT/'registered_source.py')
    write(REG,dict(iteration='I-111',scope='Later targeted saved-data integrity only. Postfreeze and postsummary; known N/C/P outcomes already available to investigators. NOT a blind preregistration, performance-gate revision, tuning experiment, new controller or physical replay.',source=sources,inputs=values,tolerance=TOLERANCE,
        own_numeric_JSONL_payloads_opened=False,existing_frozen_verifier_independent_map_checks=EXISTING_CHECKS,
        added_checks=['raw shaper target = disk28deg(native tilt + recorded contrast), with exact native target branch for zero contrast','P query times t and t+.5','C contrast/pair/query absence','projection and query metadata consistency'],
        future_normal_role='Declared ideal analytic geometry along nominal reference; never future actual robot/contact/load data.',no_physics=True,no_default_or_performance_gate_change=True))
    print(json.dumps(dict(registration=str(REG),sources=len(sources),inputs=len(values),own_JSONL_payloads_opened=False)))

def verify_bindings(reg):
    for group in ('source','inputs'):
        for name,expected in reg[group].items():
            if bind(ROOT/name)!=expected:raise AssertionError('Registered source/input changed: '+name)

def run():
    reg=json.loads(REG.read_text());verify_bindings(reg)
    settings=json.loads((BASE/'feature/settings.json').read_text());limit=np.radians(28.);lead=.5
    assert settings['max_tilt_deg']==28. and settings['preview_lead_s']==lead
    cases={}
    for arm in ('C','P'):
        checks={};rows=0;active=0
        def numeric(name,actual,expected):
            a,b=np.asarray(actual,float),np.asarray(expected,float)
            finite=a.shape==b.shape and np.isfinite(a).all() and np.isfinite(b).all()
            error=float(np.max(abs(a-b))) if finite and a.size else (0. if finite else None)
            item=checks.setdefault(name,dict(rows=0,max_abs_error=0.,tolerance=TOLERANCE,passed=True));item['rows']+=1
            if error is not None:item['max_abs_error']=max(item['max_abs_error'],error)
            item['passed']=bool(item['passed'] and finite and error<=TOLERANCE)
        def flag(name,condition):
            item=checks.setdefault(name,dict(rows=0,passed=True));item['rows']+=1;item['passed']=bool(item['passed'] and condition)
        with (BASE/f'campaign/bank_{arm}/feature_rows.jsonl').open() as f:
            for line in f:
                row=json.loads(line);feature=row['feature'];g=feature['reference_generator'];clock=float(row['time_s']);rows+=1
                native=np.asarray(g['native_theta_rad'],float);contrast=np.asarray(g['map_contrast_rad'],float);raw=native+contrast
                norm=float(np.sqrt(np.dot(raw,raw)));c_norm=float(np.sqrt(np.dot(contrast,contrast)))
                # Independent direct Euclidean projection; preserve the design's
                # zero-contrast branch instead of inducing unnecessary rounding.
                expected=native.copy() if c_norm==0. else raw*(min(1.,limit/norm) if norm else 1.)
                numeric('raw_shaper_input_projection_rad',g['raw_theta_rad'],expected)
                flag('input_projection_flag',g['input_tilt_projection_active']==bool(norm>limit))
                numeric('preview_contrast_norm_metadata_rad',g['preview_contrast_norm_rad'],c_norm)
                flag('time_and_index',abs(float(feature['time_s'])-clock)<=TOLERANCE and feature['control_index']==round(clock/.005))
                flag('variant',feature['variant']==arm)
                if arm=='C':
                    numeric('C_zero_contrast_rad',contrast,np.zeros(2));flag('C_no_pair_or_query',g['map_pair'] is None and feature['ideal_pair_queries_this_command']==0)
                else:
                    pair=g['map_pair'];flag('P_pair_and_query',pair is not None and feature['ideal_pair_queries_this_command']==1)
                    numeric('P_current_query_clock_s',pair['current_query_time_s'],clock)
                    numeric('P_future_query_clock_s',pair['future_query_time_s'],clock+lead)
                    numeric('P_pair_time_interval_s',float(pair['future_query_time_s'])-float(pair['current_query_time_s']),lead)
                    active+=int(c_norm>0.)
        outcome=json.loads((BASE/f'campaign/bank_{arm}/outcome.json').read_text())
        flag('all_recorded_rows_checked',rows==outcome['precision_rows'])
        cases['bank_'+arm]=dict(rows=rows,nonzero_contrast_rows=active,checks=checks,passed=all(x['passed'] for x in checks.values()))
    verify_bindings(reg)
    report=dict(iteration='I-111',passed=all(c['passed'] for c in cases.values()),cases=cases,registration=bind(REG),unchanged_registered_sources_inputs=True,
        scope=reg['scope'],existing_frozen_verifier_checks=EXISTING_CHECKS,physics_steps=0,no_default_or_performance_gate_change=True,
        limitation='This algebra/metadata supplement is not sensor validation, dynamic feasibility, stability or proof of causal physical benefit. Existing independent analytic map checks remain separate and must be read from their closed report.')
    write(OUT/'report.json',report);write(OUT/'artifact_manifest.json',{p.name:bind(p) for p in sorted(OUT.iterdir()) if p.is_file()})
    print(json.dumps(dict(passed=report['passed'],cases={a:v['rows'] for a,v in cases.items()},report=str(OUT/'report.json'),physics_steps=0)))
    assert report['passed']

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('action',choices=['register','run']);a=p.parse_args()
    if a.action=='register':register()
    else:
        try:run()
        except BaseException:
            write(OUT/'failure.json',dict(traceback=traceback.format_exc(),physics_steps=0));raise
