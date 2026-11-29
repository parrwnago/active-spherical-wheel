"""Small I94 arithmetic/timing contracts, not controller or simulator tests."""
import numpy as np
import verify


def test_window_tolerance_excludes_40s_despite_accumulated_clock_error():
    t=np.array([24.995,25.-2e-12,39.995,40.-2e-12,40.005])
    assert np.array_equal(verify.time_mask(t,25.,40.,False),[False,True,True,False,False])


def test_low_motion_strict_predicate_and_span_do_not_equal_occupancy():
    t=np.array([25.,25.005,25.01,25.015]); actual=np.array([.001,.0001,.0001,.0001]); desired=np.array([.02,.02,.02,.01])
    low=(actual<.001)&(desired>.01)
    rows=verify.spans(t,low)
    assert len(rows)==1 and abs(rows[0]['span_s']-.005)<1e-12 and rows[0]['sample_count']==2
    assert abs(np.r_[np.diff(t),0.][low].sum()-.01)<1e-12


def test_motion_geometry_uses_segment_distance_and_actual_up_direction():
    line=np.array([[0.,0.],[1.,0.]])
    assert np.allclose(verify.polyline_distance([[.4,.2],[2.,0.]],line),[.2,1.])
    rot=verify.rotations(np.array([[1.,0.,0.,0.],[np.cos(np.pi/4),np.sin(np.pi/4),0.,0.]]))
    assert np.allclose(verify.angle(rot[:,:,2],np.tile([0.,0.,1.],(2,1))),[0.,90.])


def test_first_difference_is_byte_exact_with_nan_and_terminal_mask_exception():
    a=np.array([[1.,np.nan],[2.,3.]])
    b=a.copy(); assert verify.first_diff(a,b) is None
    b[1,0]=4.; assert verify.first_diff(a,b)==1
    old=np.array([True,True,True]); short=old.copy(); short[-1]=False
    assert verify.first_diff(old,short)==2
