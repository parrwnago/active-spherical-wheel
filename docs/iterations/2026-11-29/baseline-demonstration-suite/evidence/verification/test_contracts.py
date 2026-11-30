"""I113 independent route/frame/settling/segment and inputtiming contracts."""
from pathlib import Path
import importlib.util,json
import numpy as np
import pytest
s=importlib.util.spec_from_file_location('i113_math_test',Path(__file__).with_name('math_checks.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
D=json.loads((Path(__file__).parents[1]/'evaluation/definitions.json').read_text())

def test_perpendicular_segment_distance_clamps_both_endpoints():
 line=np.array([[0.,0.],[1.,0.],[1.,1.]])
 np.testing.assert_allclose(m.polyline_distance([[-1.,1.],[.5,.2],[1.4,1.3]],line),[np.sqrt(2),.2,.5],atol=1e-15)


def test_world_angular_rotation_preserves_full_norm_and_differs_from_yaw_only():
 q=np.tile([np.cos(.4),np.sin(.4),0.,0.],(2,1));body=np.array([[.2,.1,.3],[0.,.5,0.]])
 world=m.rotate(q,body);np.testing.assert_allclose(np.linalg.norm(world,axis=1),np.linalg.norm(body,axis=1),atol=1e-15);assert np.linalg.norm(world[1])>abs(world[1,2])


def test_quaternion_up_angle_sign_and_tiny_angle():
 tiny=1e-8;q=np.array([[1.,0.,0.,0.],[-np.cos(tiny/2),-np.sin(tiny/2),0.,0.]])
 up=m.rotate(q,[0.,0.,1.]);np.testing.assert_allclose(m.angle_degrees(up[:1],up[1:]),[np.degrees(tiny)],atol=1e-14)


def test_independent_reference_derivatives_and_exact_goal_holds():
 for route in ['straight','s','eight']:
  T=D['moving_duration_s'][route];t=np.array([1+T*.31,1+T*.63]);eps=1e-4;a=m.known_reference(t,route,'mars');minus=m.known_reference(t-eps,route,'mars');plus=m.known_reference(t+eps,route,'mars')
  np.testing.assert_allclose((plus['reference_xy']-minus['reference_xy'])/(2*eps),a['reference_velocity_m_s'],atol=2e-10)
  np.testing.assert_allclose((plus['reference_velocity_m_s']-minus['reference_velocity_m_s'])/(2*eps),a['reference_acceleration_m_s2'],atol=2e-10)
  hold=m.known_reference(np.array([0.,1.,1+T,11+T]),route,'flat');np.testing.assert_array_equal(hold['reference_velocity_m_s'],np.zeros((4,2)));np.testing.assert_array_equal(hold['reference_acceleration_m_s2'],np.zeros((4,2)))


def test_mars_frame_rotates_reference_tangent_including_stationary_endpoints():
 t=np.array([0.,1.,17.,139.]);a=m.known_reference(t,'eight','flat');b=m.known_reference(t,'eight','mars');R=b['rotation'];o=b['origin']
 np.testing.assert_allclose(b['reference_xy'],a['reference_xy']@R.T+o,atol=1e-15);np.testing.assert_allclose(b['reference_tangent'],a['reference_tangent']@R.T,atol=1e-15);np.testing.assert_allclose(np.linalg.norm(b['reference_tangent'],axis=1),1.)


def test_fixed_final401_requirement_rejects_early_short_tail():
 t=np.arange(0.,10.005,.005);n=len(t);s={k:np.zeros(n) for k in m.KEYS};s['acceleration_50ms_3d_m_s2'][:10]=np.nan;p={'time_s':t};r=m.summarize(p,s,dict(completed=True,failure=None),'straight',D)
 assert r['final_window_censored'] and not r['performance_passed'];assert not r['performance_checks'][-1]['passed']
 t=np.arange(0.,32.5001,.005);n=len(t);s={k:np.zeros(n) for k in m.KEYS};s['acceleration_50ms_3d_m_s2'][:10]=np.nan;r=m.summarize({'time_s':t},s,dict(completed=True,failure=None),'straight',D)
 assert r['window_coverage']['final']['samples']==401 and r['performance_passed']


def test_nearest_distance_at_eight_crossing_does_not_establish_clock_tracking():
 # Same point in two distinct reference phases has opposite X tangent.
 u=np.array([.25,.75]);pos=np.column_stack([.6*(1-np.cos(2*np.pi*u)),.12*np.sin(4*np.pi*u)]);np.testing.assert_allclose(pos[0],pos[1],atol=1e-16)
 xy=np.array([[.6,0.]]);line=np.array([[0.,0.],[.6,0.],[1.2,0.],[.6,0.],[0.,0.]])
 assert m.polyline_distance(xy,line)[0]==0.;assert np.linalg.norm(xy[0]-np.array([1.2,0.]))>.5


def test_new_command_is_bound_to_following_hold_not_preceding_pose():
 spec=importlib.util.spec_from_file_location('i113_input_guard_test',Path(__file__).with_name('verify.py'));v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
 n=3;t=np.arange(n)*.005;q=np.zeros((n,10));q[:,3]=1.;u=np.zeros((n,5));u[:,0]=np.arange(n)*.1;p=dict(time_s=t,truth_time_s=t.copy(),exact_qpos=q,exact_qvel=np.zeros((n,9)),exact_requested=u,exact_applied=u.copy(),exact_previous_applied=np.vstack([np.zeros(5),u[:-1]]),exact_input_bounds=np.tile([1.5,.6,.6,.6,.6],(n,1)),command_held_after_row=np.arange(n)<n-1,exact_observer_generalized=np.zeros((n,9)),exact_observer_interval_mean=np.zeros((n,9)),exact_observer_wrench=np.zeros((n,6)),native_observer_update_count=np.ones(n,int),exact_heading_command=np.zeros((n,5)),exact_feedback_gain=np.zeros((n,5,18)),exact_error=np.zeros((n,18)),exact_clipping_command_delta=np.zeros((n,5)))
 for k in ['native_feedback_boundary_verified','declared_output_boundary_verified','original_native_output_policy_unchanged','no_truth_or_terrain_read_during_command','mirror_previous_applied_matches_physical']:p[k]=np.ones(n,bool)
 for k in ['equilibrium_command','rolling_feedforward','support_command','lqr_command','transition_command_delta','heading_command','fade_command_delta']:p['exact_'+k]=u.copy() if k=='equilibrium_command' else np.zeros((n,5))
 reference=m.known_reference(t,'straight','flat');reference['total_angular_speed_rad_s']=np.zeros(n)
 for k,nm in [('exact_reference_xy','reference_xy'),('exact_reference_velocity_m_s','reference_velocity_m_s'),('exact_reference_acceleration_m_s2','reference_acceleration_m_s2')]:p[k]=reference[nm]
 while len(p)<50:p['unused_test_field_'+str(len(p))]=np.zeros(n)
 held=dict(actual_applied=u[:-1].copy(),start_time_s=t[:-1],end_time_s=t[1:])
 assert all(v.input_integrity(p,held,reference,D,'straight').values())
 held['actual_applied']=u[1:].copy();assert not v.input_integrity(p,held,reference,D,'straight')['actual_physical_holds']
