"""Experimental heading control for the combined controller via free-shell momentum.

Why: the floor contact has no torsional friction (MuJoCo condim 3) and a single
point contact below the centre exerts no vertical moment, so the yaw-row
generalized momentum is nearly conserved. A loaded shell changing speed about
its tilted axis therefore yaws the platform (measured: about +/-4.5 deg during
lateral motion). Heading error turns lateral travel into shaft rotation, which
walks the contact latitude toward the equatorial gap (or a pole).

How: the UNLOADED shell shares the same axis. Its speed REFERENCE (not an added
torque, which the LQR would undo) is set so the yaw-row momentum matches a
desired yaw rate:

    w_free_ref = w_free + (M55 / M5f) * (r - r_des),   r_des = r_ref - k * wrap(psi - psi_ref)

M is MuJoCo's mass matrix (fork yaw row), so no inertia is hand-entered. The
original LQR tracks the reference; the reference-rate limits (4 rad/s,
20 rad/s^2) still apply. Active only on a single spherical support; faded out
between 26 mm and 16 mm from the gap so a spinning free shell is not driven
into touchdown. Belt caps and rims are left to the original controller.

Modes: ``hold`` keeps the initial heading; ``tangent`` turns the fork y axis
toward the task velocity (mod pi), rate-limited to the free-shell capacity;
``fall_line`` turns the fork x axis onto the fall line of any slope steeper
than 5 deg; ``graze`` (the DHP-01 default) holds the heading and turns toward
the fall line only while the contact would graze a polar-cap edge.
``tangent`` and a full ``fall_line`` turn were screened and not adopted
(docs/iterations/2026-11-28/dh-preview-controller/README.md).

Related upstream mechanism: ``OffroadParams(heading_reference='fall_line')``
steers with an unloaded-shell reaction TORQUE (off by default). This law
changes the unloaded shell's speed REFERENCE instead, so the LQR does not
cancel it. A research hypothesis under test, not a proof of yaw
controllability.
"""
import mujoco
import numpy as np

from .damped_capture_sampling import DampedPhaseDH
from .dh_preview_policy import DHPreviewCapture
from .model_based_sampling import geometric_support
from .regulated_capture_sampling import ReferenceLimits


def wrap(angle):
    return float((angle+np.pi) % (2*np.pi)-np.pi)


class HeadingMixin:
    def __init__(self, *args, heading_mode='hold', heading_gain=.8, max_turn_rate=.12,
                 fade_start_m=.016, fade_end_m=.026, min_axis_z=.12,
                 rest_speed_m_s=None, free_target_cap_rad_s=None, **kwargs):
        """``rest_speed_m_s``: below this task speed the free-shell reference is
        frozen (no heading chase at rest; stored momentum stays in the shell).
        ``free_target_cap_rad_s``: margin below the 4 rad/s reference limit.
        Both default to off, which reproduces the first heading campaign."""
        super().__init__(*args, **kwargs)
        if heading_mode not in ('hold', 'tangent', 'fall_line', 'graze'):
            raise ValueError('heading_mode must be hold, tangent, fall_line or graze')
        # graze: like fall_line, but turn only while the measured cap-grazing angle
        # asin(|n . fork_y|) exceeds graze_max_deg (1 deg hysteresis), i.e. rotate
        # just enough that the contact can no longer skim the 15.47 deg cap edge.
        self.graze_max_deg, self.graze_turning = 10., False
        # fall_line: on a clear slope, turn so the fork x axis lies along the fall
        # line (mod pi). The balance lean then stays in the plane in which the shell
        # axis turns, so the contact crosses a pole cleanly instead of grazing the
        # cap edge; gravity holding torque moves to the shaft (1.5 N m bound).
        self.fall_line_min_deg = 5.
        if not (0 < fade_start_m < fade_end_m and heading_gain > 0 and max_turn_rate > 0):
            raise ValueError('Heading parameters must be positive and ordered')
        self.heading_mode, self.heading_gain, self.max_turn_rate = heading_mode, heading_gain, max_turn_rate
        self.fade_start_m, self.fade_end_m, self.min_axis_z = fade_start_m, fade_end_m, min_axis_z
        self.rest_speed_m_s, self.free_target_cap_rad_s = rest_speed_m_s, free_target_cap_rad_s
        self.heading_free_target = None  # (qvel index, last moving target)
        self.heading_ref, self.heading_ref_rate, self.heading_time = None, 0., None
        self._unit = np.zeros(self.plant.model.nv)
        self._unit[5] = 1.
        self._column = np.zeros(self.plant.model.nv)
        self.heading_diagnostics = {}

    def _psi(self):
        rotation = self.plant.data.xmat[self.plant.fork_id].reshape(3, 3)
        return float(np.arctan2(rotation[1, 0], rotation[0, 0]))

    def _advance_reference(self):
        now = float(self.plant.data.time)
        if self.heading_ref is None:
            self.heading_ref = self._psi()
        dt = 0. if self.heading_time is None else max(0., now-self.heading_time)
        self.heading_time = now
        self.heading_ref_rate = 0.
        if self.heading_mode == 'tangent' and self.task_path is not None and dt > 0.:
            velocity = np.asarray(self.task_path(now)[1], float)
            if np.linalg.norm(velocity) > .03:
                # Fork y along the travel direction; either sign of y is acceptable.
                delta = wrap(np.arctan2(velocity[1], velocity[0])-np.pi/2-self.heading_ref)
                if abs(delta) > np.pi/2:
                    delta -= np.pi*np.sign(delta)
                step = float(np.clip(delta, -self.max_turn_rate*dt, self.max_turn_rate*dt))
                self.heading_ref = wrap(self.heading_ref+step)
                self.heading_ref_rate = step/dt
        if self.heading_mode == 'graze' and dt > 0.:
            normal = np.asarray(self.normal, float)
            fork_y = self.plant.data.xmat[self.plant.fork_id].reshape(3, 3)[:, 1]
            graze = float(np.degrees(np.arcsin(min(1., abs(float(normal@fork_y))))))
            sloped = np.linalg.norm(normal[:2]) > np.sin(np.radians(self.fall_line_min_deg))
            self.graze_turning = bool(sloped and graze > self.graze_max_deg-(1. if self.graze_turning else 0.))
        if (self.heading_mode == 'fall_line' or self.graze_turning) and dt > 0.:
            normal = np.asarray(self.normal, float)
            if np.linalg.norm(normal[:2]) > np.sin(np.radians(self.fall_line_min_deg)):
                delta = wrap(np.arctan2(normal[1], normal[0])-self.heading_ref)
                if abs(delta) > np.pi/2:
                    delta -= np.pi*np.sign(delta)
                step = float(np.clip(delta, -self.max_turn_rate*dt, self.max_turn_rate*dt))
                self.heading_ref = wrap(self.heading_ref+step)
                self.heading_ref_rate = step/dt

    def set_reference(self, xy, qvel, belt, acceleration):
        if getattr(self, '_restoring_reference', False):
            return super().set_reference(xy, qvel, belt, acceleration)
        qvel = np.asarray(qvel, float).copy()
        self._advance_reference()
        info = dict(active=0.)
        support = geometric_support(self.plant, self.normal)
        if support['region'] == 'sphere':
            fade = float(np.clip((abs(support['offset'])-self.fade_start_m)/(self.fade_end_m-self.fade_start_m), 0., 1.))
            free = 8 if support['offset'] >= 0 else 7          # qvel index of the UNLOADED shell
            axis_z = abs(float(support['axis']@self.normal))
            resting = False
            if self.rest_speed_m_s is not None and self.task_path is not None:
                speed = float(np.linalg.norm(self.task_path(float(self.plant.data.time))[1]))
                resting = speed < self.rest_speed_m_s
            if fade > 0. and axis_z >= self.min_axis_z:
                target = None
                if resting:
                    if self.heading_free_target is not None and self.heading_free_target[0] == free:
                        target = self.heading_free_target[1]
                else:
                    model, data = self.plant.model, self.plant.data
                    mujoco.mj_mulM(model, data, self._column, self._unit)  # column 5 == yaw row of M
                    m55, m5f = float(self._column[5]), float(self._column[free])
                    if abs(m5f) > 1e-9:
                        error = wrap(self._psi()-self.heading_ref)
                        desired = self.heading_ref_rate-self.heading_gain*error
                        target = float(data.qvel[free])+m55/m5f*(float(data.qvel[5])-desired)
                        if self.free_target_cap_rad_s is not None:
                            target = float(np.clip(target, -self.free_target_cap_rad_s, self.free_target_cap_rad_s))
                        self.heading_free_target = (free, target)
                        info = dict(error_rad=error, desired_rate=desired)
                if target is not None:
                    qvel[free] = (1.-fade)*qvel[free]+fade*target
                    info.update(active=fade, resting=resting, free_dof=free, free_reference=float(qvel[free]))
        self.heading_diagnostics = info
        return super().set_reference(xy, qvel, belt, acceleration)

    def memory(self):
        return dict(**super().memory(), heading_ref=self.heading_ref, heading_ref_rate=self.heading_ref_rate,
                    heading_time=self.heading_time, heading_free_target=self.heading_free_target,
                    graze_turning=self.graze_turning)

    def restore_memory(self, state):
        super().restore_memory(state)
        self.heading_ref, self.heading_ref_rate = state['heading_ref'], state['heading_ref_rate']
        self.heading_time = state['heading_time']
        self.heading_free_target = state['heading_free_target']
        self.graze_turning = state['graze_turning']


class HeadingDampedPhaseDH(HeadingMixin, DampedPhaseDH):
    pass


def heading_preview_variant(heading_mode='hold', **heading_options):
    """The 120 ms DH-preview arm with heading control in its inner controller."""
    class HeadingDHPreview(DHPreviewCapture):
        variant = dict(heading_mode=heading_mode, **heading_options)

        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            limits = ReferenceLimits(joint_speed_rad_s=4., joint_slew_rad_s2=20.)
            options = dict(model=self.model_options, limits=limits, heading_mode=heading_mode, **heading_options)
            self.base = HeadingDampedPhaseDH(self.plant, self.base.design.base, **options)
            self.roll = HeadingDampedPhaseDH(self.prediction, self.roll.design.base, **options)
            self.base.task_path = self.roll.task_path = self.path

    HeadingDHPreview.__name__ = f'HeadingDHPreview_{heading_mode}'
    return HeadingDHPreview
