"""I114 final nativePolyline reference contracts, no physics or map reductions."""
from pathlib import Path
import importlib.util,unittest
import numpy as np
from spherical_wheel.gazebo.mars import PolylinePath
P=Path(__file__).resolve().parent;s=importlib.util.spec_from_file_location('i114_final_polyline_contract',P/'terrain_route.py');f=importlib.util.module_from_spec(s);s.loader.exec_module(f)
class RouteContracts(unittest.TestCase):
 def test_native_reference_byte_parity(self):
  p=f.make_route();native=PolylinePath(p.waypoints,speed_m_s=.06,start_s=1.,ramp_s=1.5)
  for t in np.r_[np.linspace(0,p.end_s,1001),p.start_s+p.leg_starts,p.planned_stop_s]:
   for a,b in zip(p(t),native(t)):np.testing.assert_array_equal(a,b)
 def test_holds_and_all_corner_stops(self):
  p=f.make_route();self.assertTrue(np.all(p.lengths>.09));self.assertGreater(p.length_m,50.);self.assertAlmostEqual(p.end_s/.005,round(p.end_s/.005),places=8)
  for t in np.r_[-1.,0.,p.start_s+p.leg_starts,p.planned_stop_s,p.end_s,p.end_s+10]:
   x,v,a=p(t);np.testing.assert_allclose(v,0.,atol=1e-10);np.testing.assert_allclose(a,0.,atol=1e-10)
 def test_finite_difference_moving_legs(self):
  p=f.make_route();eps=1e-4;ve=[];ae=[]
  for start,duration in zip(p.leg_starts,p.leg_durations):
   for fraction in [.1,.3,.5,.7,.9]:
    t=p.start_s+start+duration*fraction;lo=p(t-eps);mid=p(t);hi=p(t+eps);v=(hi[0]-lo[0])/(2*eps);a=(hi[1]-lo[1])/(2*eps);ve.append(float(np.max(abs(v-mid[1]))));ae.append(float(np.max(abs(a-mid[2]))));np.testing.assert_allclose(v,mid[1],atol=1e-8,rtol=1e-6);np.testing.assert_allclose(a,mid[2],atol=1e-8,rtol=1e-6)
  print('NativePolyline FD',len(ve),'samples maxcomponent velocityerror_m_s=',max(ve),'accelerationerror_m_s2=',max(ae))
 def test_phase_and_outgoing_corner_direction(self):
  p=f.make_route();times=np.linspace(0,p.end_s,2001);phase=np.array([p.progress(t)[0] for t in times]);self.assertTrue(np.all(np.diff(phase)>=-1e-13));self.assertEqual(phase[0],0.);self.assertEqual(phase[-1],1.)
  for k in range(len(p.lengths)):
   t=p.start_s+p.leg_starts[k]+1e-10;np.testing.assert_array_equal(p.geometric_tangent(t),p.units[k])
  np.testing.assert_array_equal(p.geometric_tangent(p.end_s),p.units[-1])
 def test_spec_and_sections(self):
  p=f.make_route();q=f.route_from_spec(p.spec());self.assertEqual(p.spec(),q.spec());self.assertEqual(len(p.section_distance_breakpoints_m),len(f.SETTINGS['section_labels'])+1);self.assertTrue(np.all(np.diff(p.section_distance_breakpoints_m)>0));self.assertEqual(p.section_waypoint_indices[0],0);self.assertEqual(p.section_waypoint_indices[-1],len(p.waypoints)-1)
 def test_reference_has_no_terrain_access(self):
  p=f.make_route();self.assertNotIn('MarsYard',f.LongRoute.__init__.__code__.co_names);self.assertEqual(f.site_spec()['initial_yaw_deg'],p.heading_deg);self.assertEqual(p.goal_hold_s,10.);self.assertEqual(p.speed_m_s,.06)
if __name__=='__main__':unittest.main()
