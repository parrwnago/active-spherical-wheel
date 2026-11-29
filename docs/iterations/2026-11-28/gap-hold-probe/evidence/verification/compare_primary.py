"""Compare closed primary/independent I94 reductions, preserving definition differences."""
from pathlib import Path
from datetime import datetime,timezone
import argparse
import json
import verify

HERE=Path(__file__).resolve().parent
ROOT=verify.ROOT
KEYS={'timed_error_m':'timed_error_m','geometric_error_m':'geometric_error_m',
      'xy_speed_m_s':'xy_speed_m_s','velocity_tracking_error_m_s':'timed_velocity_residual_m_s',
      'own_up_error_deg':'native_up_error_deg','saved_native_up_error_deg':'saved_native_up_error_deg',
      'absolute_tilt_deg':'absolute_tilt_deg','total_angular_speed_rad_s':'total_angular_speed_rad_s'}
WINDOWS={'intervention':'intervention','after_release':'after_release','full_prefix':'whole_prefix'}


def register():
    verify.save(HERE/'comparison_registered_before_outcomes.json',dict(
        iteration='I-94',utc=datetime.now(timezone.utc).isoformat(),
        source={str(p.relative_to(ROOT)):verify.binding(p) for p in [Path(__file__).resolve(),HERE/'verify.py']},
        scalar_absolute_tolerance=1e-8,paired_stat_keys=['maximum','rms'],key_map=KEYS,window_map=WINDOWS,
        scope='Registered before either new outcome report was read; physics may already be running. Comparison is arithmetic agreement, not additional experiments.',
        differences='Independent acceleration requires both finite-difference endpoints within each window; primary only requires trailing endpoint. Compare full-prefix acceleration only. Independent occupancy integrates actual recorded dt versus primary sample_count*.005.'))


def run(args):
    registration=HERE/'comparison_registered_before_outcomes.json'
    reg=json.loads(registration.read_text())
    for path,expected in reg['source'].items(): assert verify.binding(ROOT/path)==expected,path
    out=HERE/'comparison_stage01';out.mkdir(exist_ok=False)
    verify.save(out/'registered_before_reports.json',dict(registration=verify.binding(registration),inputs={str(p.resolve().relative_to(ROOT)):verify.binding(p) for p in [args.primary,args.independent]}))
    p=json.loads(args.primary.read_text());i=json.loads(args.independent.read_text());rows=[]
    def check(name,left,right):
        error=abs(float(left)-float(right)); assert error<=reg['scalar_absolute_tolerance'],(name,left,right,error)
        rows.append(dict(name=name,primary=float(left),independent=float(right),absolute_error=error))
    for mine,theirs in [('native','native'),('release','release_moving_hold')]:
        a=p['arms'][theirs];b=i['metrics'][mine]
        check(mine+'.low_motion_occupancy_s',a['low_motion_sample_exposure_s'],b['low_motion_held_state_occupancy_s'])
        left=a['low_motion_spans'];right=b['low_motion_spans_at_least_0p5s'];assert len(left)==len(right)
        for j,(x,y) in enumerate(zip(left,right)):
            for pk,ik in [('start_s','start_s'),('last_sample_s','last_sample_s'),('continuous_grid_span_s','span_s'),('sample_count','sample_count')]:check(f'{mine}.span{j}.{pk}',x[pk],y[ik])
        for iw,pw in WINDOWS.items():
            for ik,pk in KEYS.items():
                for stat in reg['paired_stat_keys']:check(f'{mine}.{iw}.{ik}.{stat}',a['windows'][pw][pk][stat],b['windows'][iw][ik][stat])
        for stat in reg['paired_stat_keys']:check(f'{mine}.whole_prefix.50ms_acceleration.{stat}',a['windows']['whole_prefix']['acceleration_50ms_3d_m_s2'][stat],b['windows']['full_prefix']['acceleration_50ms_3D_m_s2'][stat])
    for key,val in p['first_difference_s'].items():
        other=i['candidate_prefix']['first_difference_per_field_s'][key]
        if val is None: assert other is None
        else:check('first_difference.'+key,val,other)
    assert p['native_all79_parity']==i['native_parity'] and all(i['native_parity'].values())
    report=dict(iteration='I-94',comparison='All comparable primary/independent quantities agree',scalar_comparisons=len(rows),maximum_absolute_error=max(x['absolute_error'] for x in rows),rows=rows,
                native79_parity_agrees=True,definition_differences=reg['differences'],not_additional_tests_or_trials=True)
    verify.save(out/'report.json',report)
    verify.save(out/'artifact_manifest.json',dict(files={f.name:verify.binding(f) for f in sorted(out.iterdir()) if f.is_file()}))
    print(json.dumps({k:v for k,v in report.items() if k!='rows'}))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--register',action='store_true');parser.add_argument('--primary',type=Path);parser.add_argument('--independent',type=Path);args=parser.parse_args()
    if args.register:register()
    else:
        assert args.primary and args.independent
        run(args)
