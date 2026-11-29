import importlib.util
from pathlib import Path
import numpy as np
import pytest
p=Path(__file__).with_name('verify.py');s=importlib.util.spec_from_file_location('i91verify',p);v=importlib.util.module_from_spec(s);s.loader.exec_module(v)

def test_rotations_and_world_angular_frame():
 q=np.array([[np.cos(np.pi/4),0,np.sin(np.pi/4),0]])
 R=v.rotations(q)
 np.testing.assert_allclose(R[0]@np.array([1.,0,0]),[0,0,-1],atol=1e-15)
 assert np.linalg.norm(R[0]@np.array([.1,.2,.3]))==pytest.approx(np.linalg.norm([.1,.2,.3]))

def test_up_angle_ignores_heading_but_not_tilt():
 a=np.array([[0.,0,1.],[1,0,0]])
 b=np.array([[0.,0,1.],[0,0,1.]])
 np.testing.assert_allclose(v.angles(a,b),[0.,90.])

def test_segment_distance_not_vertex_distance():
 line=np.array([[0.,0],[1,0],[1,1.]])
 np.testing.assert_allclose(v.polyline_distance([[.5,.2],[1.2,.5]],line),[.2,.2])

def test_closed_eight_polyline_nondegenerate():
 route=v.module(v.ROUTE,'test_i91route').make_route('eight')
 line=route.origin+np.array([route.rotation@route.shape_derivatives(u)[0]for u in np.linspace(0,1,4097)])
 assert np.linalg.norm(line[0]-line[-1])==0
 np.testing.assert_allclose(v.polyline_distance([line[0]],line),[0.])

def test_total_angular_stop_catches_nonvertical_rotation():
 defs={'limits':{'terminal_total_angular_speed_peak_rad_s':.05}}
 m=dict(terminal_window_complete=True,terminal_total_angular_speed_peak_rad_s=.06,terminal_world_z_spin_peak_rad_s=0.,terminal_goal_peak_m=0.,terminal_xy_speed_peak_m_s=0.,terminal_native_up_peak_deg=0.)
 result=v.screens(m,True,True,True,defs)
 assert not result['passed'] and result['historical_world_z_four_condition_settling']

def test_terminal_window_or_truncation_cannot_pass():
 m=dict(terminal_window_complete=False,terminal_world_z_spin_peak_rad_s=0.,terminal_goal_peak_m=None,terminal_xy_speed_peak_m_s=None,terminal_native_up_peak_deg=None)
 assert not v.screens(m,False,True,True,{'limits':{}})['passed']

def test_exact_comparison_includes_dtype():
 assert v.exact(np.array([1.]),np.array([1.]))
 assert not v.exact(np.array([1.]),np.array([1.],dtype=np.float32))


def test_i91_capacity_receipt_design_bounds_schema():
 assert v.design_bounds_valid({'design_bounds':[1.5,.6,.6,.3,.3]})
 assert not v.design_bounds_valid({'design_bounds':[1.5,.6,.6,.6,.6]})
 with pytest.raises(KeyError):v.design_bounds_valid({'original_designer_bounds':[1.5,.6,.6,.3,.3]})
