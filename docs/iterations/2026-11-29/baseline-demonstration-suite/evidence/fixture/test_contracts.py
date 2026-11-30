"""I113 source-only route/clock/frame contracts; no physics or outcomes."""
from pathlib import Path
import importlib.util,copy
import numpy as np
import pytest
s=importlib.util.spec_from_file_location('i113_test_fixture',Path(__file__).with_name('terrain_route.py'));f=importlib.util.module_from_spec(s);s.loader.exec_module(f)

def test_simple_straight_is_literal_original_reference_and_clock():
 original=f.old.make_route();new=f.make_route('straight','flat')
 assert type(new) is type(original) and new.spec()==original.spec()
 for time in np.arange(0,32.5001,.005):
  for a,b in zip(new(time),original(time)):assert a.tobytes()==b.tobytes()
 assert new.total_duration_s==32.5

@pytest.mark.parametrize('name',['s','eight'])
def test_curve_analytic_derivatives_and_exact_endpoint_holds(name):
 route=f.make_route(name,'flat');eps=1e-3
 for t in np.linspace(route.start_s+.1,route.planned_stop_s-.1,51):
  q,v,a=route(t);minus=route(t-eps);plus=route(t+eps)
  np.testing.assert_allclose((plus[0]-minus[0])/(2*eps),v,atol=2e-9,rtol=0)
  np.testing.assert_allclose((plus[1]-minus[1])/(2*eps),a,atol=2e-9,rtol=0)
 for t in [0.,route.start_s,route.planned_stop_s,route.total_duration_s]:
  _,v,a=route(t);np.testing.assert_array_equal(v,np.zeros(2));np.testing.assert_array_equal(a,np.zeros(2))
 if name=='eight':np.testing.assert_array_equal(route(0)[0],route(route.total_duration_s)[0])


def test_map_frame_rotates_all_derivatives_without_geometric_reanchor():
 for name in f.ROUTE_IDS:
  local=f.make_route(name,'flat');mars=f.make_route(name,'mars');frame=f.site_spec('mars');R=np.asarray(frame['rotation']);o=np.asarray(frame['origin_m'])
  for t in [0.,1.,1.+local.duration_s*.37,local.total_duration_s]:
   a,b=local(t),mars(t);np.testing.assert_allclose(b[0],o+R@a[0],atol=2e-15,rtol=0)
   for j in [1,2]:np.testing.assert_allclose(b[j],R@a[j],atol=1e-16,rtol=0)


def test_spec_roundtrip_rejects_mutated_geometry_and_unknown_map():
 for terrain in f.TERRAIN_IDS:
  for name in f.ROUTE_IDS:
   route=f.make_route(name,terrain);restored=f.route_from_spec(copy.deepcopy(route.spec()),name,terrain)
   assert restored.spec()==route.spec()
   broken=copy.deepcopy(route.spec());broken['duration_s']+=.005
   with pytest.raises(ValueError):f.route_from_spec(broken,name,terrain)
 with pytest.raises(ValueError):f.make_route('eight','other')


def test_tangent_certificates_and_two_distinct_eight_crossing_phases():
 for name in ['s','eight']:
  route=f.make_route(name,'flat');certificate=route.derivative_certificate();u=np.linspace(0,1,10001);tangents=np.asarray([route.shape_derivatives(x)[1] for x in u]);norm=np.linalg.norm(tangents,axis=1)
  assert norm.min()>=certificate['minimum_tangent_norm']-1e-12 and norm.max()<=certificate['maximum_tangent_norm']+1e-12
  assert certificate['global_speed_bound_m_s']<.06
 route=f.make_route('eight','flat');a,ta,_=route.shape_derivatives(.25);b,tb,_=route.shape_derivatives(.75)
 np.testing.assert_allclose(a,b,atol=1e-16);assert ta[0]>0 and tb[0]<0


def test_accumulated_control_clock_near_start_stop_end_stays_in_phase_domain():
 for name in ['s','eight']:
  route=f.make_route(name,'flat');clocks=np.cumsum(np.full(round(route.total_duration_s/.005)+3,.005))
  for boundary in [route.start_s,route.planned_stop_s,route.total_duration_s]:
   nearest=np.argmin(abs(clocks-boundary));times=list(clocks[max(0,nearest-3):nearest+4])+[np.nextafter(boundary,-np.inf),boundary,np.nextafter(boundary,np.inf)]
   for t in times:
    u,du,ddu=route.progress(t);assert 0.<=u<=1.;assert all(np.isfinite(value).all() for value in route(t));assert np.isfinite(du) and np.isfinite(ddu)
