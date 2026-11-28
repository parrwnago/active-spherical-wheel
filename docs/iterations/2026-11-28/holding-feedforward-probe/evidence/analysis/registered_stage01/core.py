"""Pure I89 endpoint/window arithmetic; immutable I86 force/COM helpers reused."""
from pathlib import Path
import importlib.util
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
I86_PATH=ROOT/'results/baseline_recovery_trace_20261128/analysis/core.py'
spec=importlib.util.spec_from_file_location('i89_immutable_i86_core',I86_PATH)
base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
legacy=base.legacy


def state_index(times,target,tolerance=1e-8):
    times=np.asarray(times,float)
    ids=np.flatnonzero(abs(times-target)<=tolerance)
    if len(ids)!=1:raise ValueError('Exactly one recorded endpoint required')
    return int(ids[0])


def state_window(times,start,end):
    """State samples include both boundaries; held intervals are separate."""
    t=np.asarray(times,float)
    return np.flatnonzero((t>=start-1e-9)&(t<=end+1e-9))


def endpoint_kinematics(sub,start,end):
    times=np.asarray(sub['time_s'])
    before=base.window_indices(times,start,end)
    if not len(before):raise ValueError('Nonempty completed-interval window required')
    root=sub['root_velocity_after'][before[-1]]-sub['root_velocity_before'][before[0]]
    com=sub['COM_velocity_after'][before[-1]]-sub['COM_velocity_before'][before[0]]
    relative=root-com
    return dict(root_velocity_change_m_s=root,COM_velocity_change_m_s=com,
        root_relative_to_COM_velocity_change_contribution_m_s=relative,
        signed_decomposition_residual_m_s=root-com-relative)


def compare_endpoints(n,h):
    keys=['root_velocity_change_m_s','COM_velocity_change_m_s',
          'root_relative_to_COM_velocity_change_contribution_m_s']
    return {key:np.asarray(h[key])-np.asarray(n[key]) for key in keys}


def command_ledger(raw,commands):
    requested=sum(raw[key] for key in commands[:-1])
    applied=requested+raw[commands[-1]]
    blocks=-np.einsum('nij,nj->ni',raw['exact_feedback_gain'],raw['exact_error'])
    return dict(requested_ledger_max_error=float(np.max(abs(requested-raw['exact_requested']))),
        applied_ledger_max_error=float(np.max(abs(applied-raw['exact_applied']))),
        lqr_ledger_max_error=float(np.max(abs(blocks-raw['exact_lqr_command']))),
        box_clipping_identity=bool(np.array_equal(np.clip(raw['exact_requested'],
            -raw['exact_input_bounds'],raw['exact_input_bounds']),raw['exact_applied'])))


def descriptive_resolution(delta,floors):
    """Fixed engineering labels, never a statistical significance or fix gate."""
    return dict(velocity_above_floor=bool(np.linalg.norm(delta['root_velocity_m_s'][:2])>=floors['velocity_m_s']),
        COM_velocity_above_floor=bool(np.linalg.norm(delta['COM_velocity_m_s'][:2])>=floors['velocity_m_s']),
        path_above_floor=bool(abs(delta['path_distance_m'])>=floors['path_m']),
        native_up_above_floor=bool(abs(delta['native_up_error_deg'])>=floors['native_up_deg']))


def first_changed_row(n,h,key):
    a,b=np.asarray(n[key]),np.asarray(h[key])
    if a.shape!=b.shape or a.dtype!=b.dtype:raise ValueError('Equal shape/dtype required')
    changed=np.any(np.ascontiguousarray(a).view(np.uint8).reshape(len(a),-1)!=
                   np.ascontiguousarray(b).view(np.uint8).reshape(len(b),-1),axis=1)
    ids=np.flatnonzero(changed)
    return None if not len(ids) else int(ids[0])
