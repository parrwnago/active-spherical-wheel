"""Focused current nativePolyline reference contracts; zero plant physics."""
from pathlib import Path
import sys,unittest
import numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE));sys.path.insert(0,str(HERE.parent/'verification'))
from reference_math import Reference

class PolylineContracts(unittest.TestCase):
    def native(self):
        from spherical_wheel.gazebo.mars import PolylinePath
        return PolylinePath([[-3.,-4.],[-2.6,-4.],[.5,-2.],[1.,.5],[3.,1.]],speed_m_s=.06)
    def test_independent_piecewise_cruise_and_corner_boundaries(self):
        native=self.native();reference=Reference(native.spec())
        junctions=native.start_s+native.leg_starts
        times=np.sort(np.r_[0.,np.linspace(native.start_s,native.start_s+native.duration_s,4001),junctions-1e-8,junctions,junctions+1e-8,10.+native.duration_s])
        actual=np.asarray([native(float(t)) for t in times]);own=reference.at(times)
        for key,column in [('reference_xy',0),('reference_velocity_m_s',1),('reference_acceleration_m_s2',2)]:
            np.testing.assert_allclose(own[key],actual[:,column],atol=1e-10,rtol=0)
    def test_corners_stop_and_outgoing_tangent_convention(self):
        native=self.native();reference=Reference(native.spec())
        clocks=native.start_s+native.leg_starts
        own=reference.at(np.r_[clocks,native.start_s+native.duration_s+10.])
        np.testing.assert_allclose(own['reference_velocity_m_s'],0,atol=1e-12,rtol=0)
        np.testing.assert_allclose(own['reference_acceleration_m_s2'],0,atol=1e-12,rtol=0)
        np.testing.assert_allclose(own['reference_tangent'],np.vstack([native.units,native.units[-1]]),atol=1e-12,rtol=0)
        np.testing.assert_allclose(own['reference_xy'],native.waypoints,atol=1e-12,rtol=0)
    def test_position_derivative_within_legs(self):
        native=self.native();reference=Reference(native.spec())
        clocks=np.r_[native.start_s+native.leg_starts+.5,native.start_s+native.leg_starts+native.leg_durations/2,native.start_s+native.leg_starts+native.leg_durations-.5]
        h=1e-4
        plus,minus=reference.at(clocks+h),reference.at(clocks-h)
        actual=reference.at(clocks)
        np.testing.assert_allclose((plus['reference_xy']-minus['reference_xy'])/(2*h),actual['reference_velocity_m_s'],atol=2e-9,rtol=0)
        np.testing.assert_allclose((plus['reference_velocity_m_s']-minus['reference_velocity_m_s'])/(2*h),actual['reference_acceleration_m_s2'],atol=2e-9,rtol=0)
    def test_grid_ceil_end_full_goal_and_terminal_row(self):
        native=self.native();stop=native.start_s+native.duration_s
        end=np.ceil((stop+10.)/.005-1e-10)*.005
        self.assertGreaterEqual(end-stop,10.-1e-10);self.assertLess(end-stop,10.005+1e-10)
        clock=np.arange(round(end/.005)+1)*.005
        self.assertEqual(np.count_nonzero(clock>=end-2.-1e-8),401)
        held=np.arange(len(clock))<len(clock)-1
        self.assertFalse(held[-1]);self.assertEqual(held.sum(),len(clock)-1)
    def test_native_minimum_leg_domain_is_enforced(self):
        specification=self.native().spec()
        specification['waypoints']=[[0.,0.],[.05,0.]]
        with self.assertRaises(ValueError):Reference(specification)

if __name__=='__main__':unittest.main()
