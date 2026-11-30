"""I114 final nativePolyline source/reference proof, before any plant run."""
from pathlib import Path
import argparse,json,sys
import numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'evaluation'));sys.path.insert(0,str(HERE))
import common as io
from reference_math import Reference

def main(output):
    out=output.resolve();out.mkdir(parents=True,exist_ok=False)
    d=json.loads((io.BASE/'evaluation/definitions.json').read_text())
    directory=io.BASE/d['static_validation_relative']
    paths=[Path(__file__),HERE/'reference_math.py',io.BASE/'fixture/terrain_route.py',io.BASE/'fixture/settings.json',io.BASE/'evaluation/definitions.json',directory/'route_spec.json',directory/'sections.json']
    io.save(out/'registered_before_reference_arithmetic.json',dict(iteration='I-114',inputs={str(path.relative_to(io.ROOT)):io.bind(path) for path in paths},scope='Finalgeometry source-bound beforeindependent referencearithmetic; no casearrays orphysics. Exact nativePolyline waypointsegments, no densecurve approximation.'))
    for path in paths:
        import shutil
        destination=out/'source'/path.relative_to(io.ROOT);destination.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(path,destination)
    fixture=io.module(io.BASE/'fixture/terrain_route.py','i114_static_final_polyline')
    route=fixture.make_route('long','mars');independent=Reference(d['route_spec'])
    corners=route.start_s+route.leg_starts
    clocks=np.sort(np.r_[0.,np.linspace(route.start_s,route.planned_stop_s,d['static_reference_samples']),corners-1e-8,corners,corners+1e-8,route.end_s])
    actual=np.asarray([route(float(clock)) for clock in clocks]);expected=independent.at(clocks)
    errors={key:float(np.max(abs(expected[key]-actual[:,i]))) for i,key in enumerate(['reference_xy','reference_velocity_m_s','reference_acceleration_m_s2'])}
    errors['reference_tangent']=float(np.max(abs(expected['reference_tangent']-np.asarray([fixture.phase_tangent(route,float(clock)) for clock in clocks]))))
    errors['reference_phase_u']=float(np.max(abs(expected['reference_phase_u']-np.asarray([fixture.reference_phase(route,float(clock))[0] for clock in clocks]))))
    endpoints=independent.at(np.r_[corners,route.planned_stop_s,route.end_s])
    checks=dict(reference_agreement=max(errors.values())<=1e-9,
        exact_native_waypoint_segments=np.array_equal(np.asarray(d['route_spec']['waypoints']),route.waypoints),
        zero_corner_velocity_acceleration=float(np.max(abs(endpoints['reference_velocity_m_s'])))<=1e-10 and float(np.max(abs(endpoints['reference_acceleration_m_s2'])))<=1e-10,
        physical_end_on_5ms_grid=abs(round(route.end_s/.005)*.005-route.end_s)<1e-8,
        full_goal_hold=10.-1e-10<=route.end_s-route.planned_stop_s<10.005+1e-10)
    r=dict(iteration='I-114',passed=all(checks.values()),checks=checks,reference_samples=len(clocks),maximum_absolute_errors=errors,
        reference_method='ExistingnativePolyline perlegclosedformcruise, genuinezero-v/a stops ateveryinteriorcorner; outgoingleg tangent atjunction/finalheldlastdirection. Independent arithmetic nofixture/native ref import. Spatialpolyline uses EXACT originalwaypointsegments, no≥2mm orotherdiscretization claim.',
        interior_stops=len(route.waypoints)-2,minimum_leg_m=float(np.min(route.lengths)),no_physics=True,no_case_arrays_read=True)
    io.save(out/'report.json',r);print(json.dumps(r));assert r['passed']

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=HERE/'static_reference_stage02');main(p.parse_args().output)
