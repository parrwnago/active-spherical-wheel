"""I100 pure cancellation of one feedback output, not a contact policy."""
import numpy as np


def cancel_belt_feedback(native_command,lqr_command,time_s,settings):
    native=np.asarray(native_command,float);lqr=np.asarray(lqr_command,float)
    if native.shape!=(5,) or lqr.shape!=(5,) or not np.isfinite(np.r_[native,lqr]).all():
        raise ValueError('Finite five-channel native and LQR commands required')
    now=float(time_s);dt=float(settings['control_dt_s'])
    if not np.isfinite(now) or now<0 or not np.isfinite(dt) or dt<=0:raise ValueError('time/grid')
    index=int(round(now/dt))
    if abs(now-index*dt)>1e-7:raise ValueError('time must lie on fixed control grid')
    active=settings['start_control_index']<=index<settings['stop_control_index']
    channel=int(settings['command_index'])
    if channel!=4:raise ValueError('This frozen probe changes only belt B')
    delta=np.zeros(5);used=native.copy()
    # Outside the gate even an addition of zero is avoided, preserving signed
    # zeros and the exact pre-intervention native command bit pattern.
    if active:
        delta[channel]=-lqr[channel]
        if delta[channel]!=0.:used[channel]+=delta[channel]
    return dict(time_s=now,control_index=index,active_window=bool(active),
        native_lqr_command=lqr.copy(),feedback_mask_delta=delta.copy(),
        extra_presync_command=delta.copy(),native_presync_command=native.copy(),
        used_presync_command=used,feedback_value_changed=bool(delta[channel]!=0.))
