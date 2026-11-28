"""I89 prospective contracts: completed holds, endpoint causality, signed ledgers."""
import numpy as np
import pytest
from core import base,state_index,state_window,endpoint_kinematics,compare_endpoints,command_ledger,descriptive_resolution,first_changed_row


def test_active_interval_excludes_entry_and_includes_pre_release_endpoint():
    t=np.array([105.535,105.536,105.635,105.636])
    np.testing.assert_array_equal(base.window_indices(t,105.535,105.635),[1,2])
    np.testing.assert_array_equal(state_window(t,105.535,105.635),[0,1,2])


def test_exact_state_endpoint_required():
    assert state_index([105.63,105.635,105.64],105.635)==1
    with pytest.raises(ValueError):state_index([105.63,105.64],105.635)


def test_root_COM_signed_decomposition_not_norm_ratio():
    a=dict(time_s=np.array([1.001,1.002]),root_velocity_before=np.array([[1,0,0],[2,0,0.]]),
        root_velocity_after=np.array([[2,0,0],[4,-2,0.]]),COM_velocity_before=np.zeros((2,3)),
        COM_velocity_after=np.array([[.5,0,0],[1,1,0.]]))
    x=endpoint_kinematics(a,1.,1.002)
    np.testing.assert_array_equal(x['root_velocity_change_m_s'],[3,-2,0])
    np.testing.assert_array_equal(x['root_relative_to_COM_velocity_change_contribution_m_s'],[2,-3,0])
    np.testing.assert_array_equal(x['signed_decomposition_residual_m_s'],0)
    np.testing.assert_array_equal(compare_endpoints(x,x)['root_velocity_change_m_s'],0)


def test_command_contributions_can_cancel_without_actual_clipping():
    z=np.zeros((2,5)); r=dict(a=z+2,b=z-1.9,clip=z,
        exact_requested=z+.1,exact_applied=z+.1,exact_input_bounds=z+1,
        exact_feedback_gain=np.zeros((2,5,18)),exact_error=np.zeros((2,18)),exact_lqr_command=z)
    got=command_ledger(r,['a','b','clip'])
    assert got['box_clipping_identity'] and got['requested_ledger_max_error']<1e-14


def test_fixed_floors_are_descriptive_and_retain_signed_effects():
    delta=dict(root_velocity_m_s=np.array([-.0003,0,0]),COM_velocity_m_s=np.zeros(3),path_distance_m=-.0001,native_up_error_deg=.02)
    got=descriptive_resolution(delta,dict(velocity_m_s=.0002,path_m=.0002,native_up_deg=.01))
    assert got==dict(velocity_above_floor=True,COM_velocity_above_floor=False,path_above_floor=False,native_up_above_floor=True)


def test_first_changed_row_preserves_signed_zero_bytes():
    n={'x':np.array([[0.],[0.]])};h={'x':np.array([[0.],[-0.]])}
    assert first_changed_row(n,h,'x')==1
