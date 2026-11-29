"""Opt-in yaw damping at rest for the native hardware controller (NRYD: native rest-yaw damping).

Observation (native ``hardware`` mode, MuJoCo ensemble of DHP-01/02): after
the path ends, the residual platform yaw rate does not decay (for example
-0.098 rad/s held for 3 s on bank_circle s1). The free shell then receives
essentially zero command, so the ``settled`` gate fails on yaw alone in 8 of
the 46 native runs.

The native flat gain library barely tracks the free shell's own speed
(gain about 1e-3 N m per rad/s), so changing that shell's speed reference, as
the DH-preview heading law does, has no lever here. The only yaw actuator is
a free-shell torque, i.e. upstream's own ``OffroadController._heading_torque``
helper (off by default). This module reuses that helper's free-shell
selection, lever check, sign convention and torque limit, but applies only
its yaw-rate damping term, and only once the task path has run and its
reference has stayed below 0.02 m/s for 0.5 s.
Everything else is the unchanged native controller.
"""
import mujoco
import numpy as np

from ..offroad_control import OffroadController


class RestYawDampingController(OffroadController):
    """Native controller plus free-shell yaw-rate damping once the path is at rest."""
    def __init__(self, *args, rest_speed_m_s=.02, rest_hold_s=.5, free_speed_cap_rad_s=10., **kwargs):
        super().__init__(*args, **kwargs)
        self.rest_speed_m_s, self.rest_hold_s = float(rest_speed_m_s), float(rest_hold_s)
        self.free_speed_cap_rad_s = float(free_speed_cap_rad_s)
        self.last_rest_damping = np.zeros(5)
        self._slow_since = None
        self._task_speed = float('inf')
        self._has_moved = False

    def command(self, xy, velocity, acceleration):
        self._task_speed = float(np.linalg.norm(velocity))
        self._has_moved |= self._task_speed >= self.rest_speed_m_s
        now = float(self.plant.data.time)
        if self._task_speed >= self.rest_speed_m_s:
            self._slow_since = None
        elif self._slow_since is None:
            self._slow_since = now
        return super().command(xy, velocity, acceleration)

    def _resting(self):
        # Only after the path has run and the reference has stayed slow for
        # rest_hold_s: the start is left native (damping before the start
        # disturbed bank_circle) and momentary stops, such as bumps_square's
        # corners, do not trigger it (they did with an instantaneous test).
        return (self._has_moved and self._slow_since is not None
                and float(self.plant.data.time)-self._slow_since >= self.rest_hold_s)

    def _free_shells(self):
        """Command indices (1 = shell A, 2 = shell B) of unloaded shells, as upstream's helper selects them."""
        if self._held is None:
            return []
        loads = self._held['loads']
        total = sum(loads.values())
        return [index for index, name in ((1, 'shell_A'), (2, 'shell_B')) if loads[name] <= .05*total]

    def _damped_shells(self):
        """Free shells the damper may use now: at rest, and below the speed cap.

        The cap hands a fast free shell straight back to native. Mars-yard
        finding: a free shell was driven to 23.5 rad/s while yaw grew. Stopping
        0.25 rad/s of yaw with a 0.3-0.4 vertical lever needs about 8 rad/s, so
        a 3.5 rad/s cap stopped damping too early (slick_figure8 s7); 10 rad/s."""
        if not self._resting():
            return []
        return [index for index in self._free_shells()
                if abs(float(self.plant.data.qvel[6+index])) <= self.free_speed_cap_rad_s]

    def _terrain_feedback(self, qref, vref, feedforward, normal, measurement, touching):
        # Measured: at rest the LQR cancels an added damping torque. Removing only
        # the free row's yaw-rate and own-speed terms was not enough (yaw stayed
        # 0.12-0.25 rad/s); the cancellation also runs through other rows. So with a
        # damped free shell, the yaw-rate error and that shell's speed error are
        # zeroed for the whole LQR (references follow the actual rates). All other
        # error terms, including the free shell's roll help to balance, stay native.
        shells = self._damped_shells()
        if shells:
            vref = np.array(vref, copy=True)
            vref[5] = self.plant.data.qvel[5]
            for index in shells:
                vref[6+index] = self.plant.data.qvel[6+index]
        return super()._terrain_feedback(qref, vref, feedforward, normal, measurement, touching)

    def _heading_torque(self, yaw):
        torque, error = super()._heading_torque(yaw)  # zero unless the upstream helper is enabled
        self.last_rest_damping = np.zeros(5)
        shells = self._damped_shells()
        params, plant = self.params, self.plant
        vertical = float(plant.data.xmat[self.carrier_id].reshape(3, 3)[2, 0])
        if not shells or abs(vertical) < params.heading_min_lever:
            return torque, error
        velocity = np.empty(6)
        mujoco.mj_objectVelocity(plant.model, plant.data, mujoco.mjtObj.mjOBJ_BODY, plant.fork_id, velocity, 0)
        wanted = -params.heading_damping*velocity[2]
        # As upstream: motor torque t on a free shell reacts on the platform as -t * axis.
        each = float(np.clip(-wanted/vertical, -params.heading_torque_limit_Nm, params.heading_torque_limit_Nm))
        damping = np.zeros(5)
        damping[shells] = each/len(shells)
        self.last_rest_damping = damping
        return torque+damping, error
