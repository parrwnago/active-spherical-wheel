"""Focused geometricplanner contracts, not robot/control tests."""
from pathlib import Path
import importlib.util,unittest
import numpy as np
s=importlib.util.spec_from_file_location('i114_scenic_contract',Path(__file__).with_name('scenic_plan.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
class PlannerContracts(unittest.TestCase):
 def test_triangle_height_and_projection(self):
  tri=np.array([[[0,0,2],[1,0,2.5],[1,1,2.5]],[[0,0,2],[1,1,2.5],[0,1,2]]],float);i=m.TriangleIndex(tri,cell_m=.2)
  np.testing.assert_allclose(i.top([[.1,.2],[.7,.3],[1.,1.]]),[2.05,2.35,2.5]);self.assertTrue(np.isneginf(i.top([[2,2]])[0]));self.assertEqual(i.clearance([.5,.5]),0.);self.assertAlmostEqual(i.clearance([1.3,.5]),.3)
 def test_astar_metric_and_no_corner_cut(self):
  cost=np.ones((5,5));blocked=np.zeros((5,5),bool);p,r=m.astar(cost,blocked,(0,0),(4,4),.1);self.assertAlmostEqual(r['cost'],.4*np.sqrt(2));self.assertTrue(np.all(np.diff(p,axis=0)==1))
  blocked=np.array([[False,True],[False,False]]);p,r=m.astar(np.ones((2,2)),blocked,(0,0),(1,1),1.);self.assertEqual(r['cost'],2.);self.assertEqual(p.tolist(),[[0,0],[1,0],[1,1]])
 def test_native_facet_plane(self):
  class Yard:
   size=2.;spacing=1.;count=3
   heights=np.array([[1+.1*x+.2*y for x in [-1,0,1]] for y in [1,0,-1]])
  x,y=np.meshgrid(np.linspace(-.8,.8,7),np.linspace(-.8,.8,7));np.testing.assert_allclose(m.facet_field(Yard(),x,y),np.degrees(np.arctan(np.hypot(.1,.2))),atol=1e-12)
 def test_simplification_preserves_barrier(self):
  points=np.array([[0,0],[0,1],[0,2],[1,2],[2,2]],float);blocked=np.zeros((3,3),bool);blocked[1,1]=True;xs=ys=np.arange(3.)
  knots,ids=m.simplify(points,blocked,xs,ys,{'simplify_line_sampling_m':.04,'simplify_max_deviation_m':5.,'spline_max_knot_spacing_m':.5})
  for a,b in zip(knots[:-1],knots[1:]):
   p=np.linspace(a,b,100);ix=np.rint(p[:,0]).astype(int);iy=np.rint(p[:,1]).astype(int);self.assertFalse(blocked[iy,ix].any())
 def test_chronological_loop_erasure(self):
  p=m.erase_loops([[0,0],[0,1],[1,1],[0,1],[0,2],[0,3]])
  self.assertEqual(p.tolist(),[[0,0],[0,1],[0,2],[0,3]])
  large=[[0,0],[0,10],[10,10],[10,0],[0,0],[0,-1]]
  self.assertEqual(m.erase_loops(large,max_arc_m=4,cell_m=1).tolist(),large)
 def test_global_smoothing_exact_endpoints(self):
  p=m.smooth_polyline([[0,0],[3,0],[3,3]],.6,.1,.25)
  np.testing.assert_array_equal(p[0],[0,0]);np.testing.assert_array_equal(p[-1],[3,3]);self.assertTrue(np.isfinite(p).all());self.assertTrue(np.all(np.diff(p[:,0])>=-1e-10));self.assertTrue(np.all(np.diff(p[:,1])>=-1e-10))
if __name__=='__main__':unittest.main()
