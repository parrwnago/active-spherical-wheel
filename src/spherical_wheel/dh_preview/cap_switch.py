"""Experimental shell/belt law switching with memory at the polar-cap edge.

Diagnosis (bank_circle, seed 7, instrumented bit-identical re-run): on a 6 deg
side slope the body's balance lean plus the ground tilt put the ground normal
~14 deg out of the plane in which the shell axis turns, so the contact can only
GRAZE the 15.47 deg cap edge. It alternates physically between shell and belt
(with short lift-offs). The original blend, ``belt_weight`` = smoothstep over
+/-1 deg with no memory, then flips the feedback law every few tens of ms: the
shell law drives an unloaded shell (rate error to 13 rad/s in 60 ms), the belt
law saturates the shaft (-7 N m vs 1.5) and the wheel bounces and falls.

Modes (gains, references and geometry unchanged; only the blend weight):
  hysteresis  a discrete shell/belt mode changes only when the polar angle
              passes ``cap + enter_deg`` (into belt) or ``cap + exit_deg`` (back
              to shell); the weight then ramps linearly over ``ramp_s``.
              enter < exit. Symmetric: (-1, +1). Belt-biased: (+0.5, +2).
  filter      the original geometric weight, first-order low-passed (tau_s).

The weight state is part of controller memory, so the DH preview's private
roll inherits it exactly. A research variant under test, not a stability proof.

Outcome on the 5 bank_circle seeds (2026-11-28 screening): hysteresis and
filter made falls MORE frequent (4-5/5); a +/-3 deg band alone did not remove
the falls. The switching rule was a symptom. NOT adopted.

ADOPTED instead (TheSphere campaign outputs/bank_fix_variants_20261128):
``SlipGuardMixin`` below, a traction guard that stops the loaded-shell LQR from
driving a shell that has left the ground. With heading v2 it reached 14-15/20
passes on the 20-job seed ensemble (GitHub native 14/20); see
docs/iterations/2026-11-28/dh-preview-controller/README.md.
"""
import numpy as np

from .damped_capture_sampling import DampedPhaseDH
from .dh_preview_policy import DHPreviewCapture
from .heading_control import HeadingMixin
from .regulated_capture_sampling import ReferenceLimits


class CapSwitchMixin:
    def __init__(self, *args, cap_mode='hysteresis', cap_enter_deg=-1., cap_exit_deg=1.,
                 cap_ramp_s=.08, cap_tau_s=.1, cap_half_band_deg=3., **kwargs):
        super().__init__(*args, **kwargs)
        if cap_mode not in ('hysteresis', 'filter', 'wide'):
            raise ValueError('cap_mode must be hysteresis, filter or wide')
        self.cap_half_band_deg = float(cap_half_band_deg)
        if cap_mode == 'hysteresis' and not cap_enter_deg < cap_exit_deg:
            raise ValueError('Hysteresis needs enter < exit')
        if min(cap_ramp_s, cap_tau_s) <= 0:
            raise ValueError('Ramp and filter times must be positive')
        self.cap_mode, self.cap_enter_deg, self.cap_exit_deg = cap_mode, float(cap_enter_deg), float(cap_exit_deg)
        self.cap_ramp_s, self.cap_tau_s = float(cap_ramp_s), float(cap_tau_s)
        self.cap_deg = float(self.design.base.cap_deg)
        self.cap_state = None                       # [belt mode, weight, time]
        geometric = self.design.belt_weight         # original memoryless blend
        self.design.belt_weight = lambda polar, *a, **k: self._cap_weight(float(polar), geometric)

    def _cap_weight(self, polar_rad, geometric):
        if self.cap_mode == 'wide':  # memoryless, same smoothstep, wider band
            return float(self.design.base.belt_weight(polar_rad, half_band_deg=self.cap_half_band_deg))
        now = float(self.plant.data.time)
        polar = float(np.degrees(polar_rad))
        if self.cap_state is None:
            self.cap_state = [polar < self.cap_deg, float(geometric(polar_rad)), now]
        belt, weight, last = self.cap_state
        dt = max(0., now-last)
        if self.cap_mode == 'hysteresis':
            if belt and polar > self.cap_deg+self.cap_exit_deg:
                belt = False
            elif not belt and polar < self.cap_deg+self.cap_enter_deg:
                belt = True
            step = dt/self.cap_ramp_s
            weight = float(np.clip(1. if belt else 0., weight-step, weight+step))
        else:
            weight += dt/(self.cap_tau_s+dt)*(float(geometric(polar_rad))-weight)
        self.cap_state = [belt, weight, now]
        return weight

    def memory(self):
        return dict(**super().memory(), cap_state=None if self.cap_state is None else list(self.cap_state))

    def restore_memory(self, state):
        super().restore_memory(state)
        self.cap_state = None if state['cap_state'] is None else list(state['cap_state'])


class SlipGuardMixin:
    """Traction guard for the shell at the geometric contact (no load sensing).

    A shell that rolls without slip must spin at the rate that zeroes the
    tangential velocity of its material point at the contact; this follows from
    the full state. If it deviates by more than ``slip_threshold_rad_s`` the
    shell is no longer rolling on the ground (lifted off, on the belt, or
    slipping), and the loaded-shell LQR gain -- tuned for the whole robot's
    reflected inertia, ~20x the free shell's -- would drive it unstable. Its
    torque is then replaced by a gentle pull back toward the rolling-consistent
    rate, clipped to the input bound. Rolling shells (deviation ~0) are untouched.
    """
    def __init__(self, *args, slip_threshold_rad_s=2., slip_gain_Nms=.05, slip_lever_reg_m=.004, **kwargs):
        super().__init__(*args, **kwargs)
        if min(slip_threshold_rad_s, slip_gain_Nms, slip_lever_reg_m) <= 0:
            raise ValueError('Slip guard parameters must be positive')
        self.slip_threshold, self.slip_gain, self.slip_reg = slip_threshold_rad_s, slip_gain_Nms, slip_lever_reg_m
        import mujoco
        self._mj = mujoco
        self._jac = np.zeros((3, self.plant.model.nv))
        self._shell_ids = [mujoco.mj_name2id(self.plant.model, mujoco.mjtObj.mjOBJ_BODY, n) for n in ('shell_A', 'shell_B')]
        self.slip_diagnostics = {}

    def command(self):
        from .model_based_sampling import geometric_support
        u = np.asarray(super().command(), float).copy()
        model, data, bounds = self.plant.model, self.plant.data, self.plant.bounds
        normal = np.asarray(self.normal, float)
        support = geometric_support(self.plant, normal)
        radius = float(self.plant.config['geometry']['sphere_radius_m'])
        sides = (0, 1) if support['region'] == 'rim' else ((0,) if support['offset'] >= 0 else (1,))
        projection = np.eye(3)-np.outer(normal, normal)
        guarded = {}
        for side in sides:
            dof, index = 7+side, 1+side
            offset = support['points'][side] if support['region'] == 'rim' else -radius*normal
            self._mj.mj_jac(model, data, self._jac, None, data.qpos[:3]+offset, self._shell_ids[side])
            lever = projection@self._jac[:, dof]
            other = projection@(self._jac@data.qvel)-lever*data.qvel[dof]
            rolling = -float(lever@other)/(float(lever@lever)+self.slip_reg**2)
            deviation = float(data.qvel[dof])-rolling
            if abs(deviation) > self.slip_threshold:
                u[index] = float(np.clip(-self.slip_gain*deviation, -bounds[index], bounds[index]))
                guarded[side] = deviation
        self.slip_diagnostics = guarded
        return u


def cap_preview_variant(heading=None, prepare=None, slip=None, **cap_options):
    """DH preview whose inner controller switches shell/belt laws differently.

    ``heading``: None, or HeadingMixin options (e.g. the v2 settings).
    ``slip``: None, or SlipGuardMixin options ({} for the defaults).
    ``prepare`` (incoming-part synchronization) was a rejected research variant
    and is not part of this port.
    ``cap_options`` empty keeps the original memoryless +/-1 deg blend.
    """
    if prepare:
        raise ValueError('The synchronization research variant is not ported; use prepare=None')
    bases = (((SlipGuardMixin,) if slip is not None else ())+((CapSwitchMixin,) if cap_options else ())+
             ((HeadingMixin,) if heading is not None else ())+(DampedPhaseDH,))
    controller = type('Variant'+''.join(b.__name__[:4] for b in bases), bases, {})
    options = dict(cap_options, **(heading or {}), **(slip or {}))

    class CapDHPreview(DHPreviewCapture):
        variant = dict(heading=heading, **cap_options)

        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            limits = ReferenceLimits(joint_speed_rad_s=4., joint_slew_rad_s2=20.)
            self.base = controller(self.plant, self.base.design.base, model=self.model_options, limits=limits, **options)
            self.roll = controller(self.prediction, self.roll.design.base, model=self.model_options, limits=limits, **options)
            self.base.task_path = self.roll.task_path = self.path

    CapDHPreview.__name__ = 'CapDHPreview'
    return CapDHPreview
