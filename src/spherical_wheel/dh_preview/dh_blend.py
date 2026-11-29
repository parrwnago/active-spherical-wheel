"""DH-model state measurement and the v3/v4 shell/belt blend (verbatim port).

Extracted unchanged from the research harness that first compared these laws
(TheSphere ``scripts/compare_controllers_mujoco.py``): only the three adapter
classes and two rotation helpers are kept; the experiment runner is not.

Joint mapping (verified against MuJoCo joint axes): q1 = phi + pi/2,
q2 = alpha_A, q4 = -alpha_B. The design object is ``balance_lqr.AnalyticBalanceLQR``.
"""
import mujoco
import numpy as np

def quat_to_matrix(q):
    m = np.empty(9); mujoco.mju_quat2Mat(m, q); return m.reshape(3, 3)


def rotvec(Rm):
    angle = np.arccos(np.clip((np.trace(Rm) - 1) / 2, -1, 1))
    if angle < 1e-9:
        return np.zeros(3)
    return angle / (2 * np.sin(angle)) * np.array([Rm[2, 1] - Rm[1, 2], Rm[0, 2] - Rm[2, 0], Rm[1, 0] - Rm[0, 1]])


class DHControllerAdapter:
    """Measures the DH-model state from MuJoCo and maps commands back.
    Joint mapping (verified against MuJoCo joint axes): q1 = phi + pi/2, q2 = alpha_A, q4 = -alpha_B."""

    def __init__(self, plant, design, belt_enabled=True):
        self.plant, self.design, self.belt_enabled = plant, design, belt_enabled
        m = plant.model
        self.jA = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'shell_A_joint')
        self.carrier = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'carrier')
        self.R = design.geo.R
        self.anchor = plant.data.qpos[:2].copy()
        self.belt = np.zeros(2)          # current belt speed commands
        self.mode_log = []

    def _carrier_contact_velocity(self):
        d, m = self.plant.data, self.plant.model
        point = d.qpos[:3] - np.array([0, 0, self.R])
        jac = np.zeros((3, m.nv))
        mujoco.mj_jac(m, d, jac, None, point, self.carrier)
        return jac @ d.qvel

    def measure(self):
        d = self.plant.data
        Rf = quat_to_matrix(d.qpos[3:7])
        yaw = np.arctan2(Rf[1, 0], Rf[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        Rz = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
        tilt = rotvec(Rz @ Rf)
        omega = Rz @ (Rf @ d.qvel[3:6])
        p_err = Rz[:2, :2] @ (d.qpos[:2] - self.anchor)
        w = np.array([d.qvel[6], d.qvel[7], -d.qvel[8]])
        a_world = d.xaxis[self.jA].copy()
        a = Rz @ a_world
        e = Rz @ (Rf @ np.array([0, 1., 0]))
        s_match = -float(e @ (Rz @ self._carrier_contact_velocity()))
        return np.r_[p_err, tilt[:2], omega, w], np.arctan2(a[0], a[2]), a_world, s_match

    def command(self):
        d = self.plant.data
        Rf = quat_to_matrix(d.qpos[3:7])
        yaw = np.arctan2(Rf[1, 0], Rf[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        Rz = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])           # world -> heading
        tilt = rotvec(Rz @ Rf)                                      # heading-frame tilt, yaw removed
        omega = Rz @ (Rf @ d.qvel[3:6])                             # free-joint angular velocity is local
        p_err = (Rz[:2, :2] @ (d.qpos[:2] - self.anchor))
        w = np.array([d.qvel[6], d.qvel[7], -d.qvel[8]])
        a = Rz @ d.xaxis[self.jA]
        q1_eff = np.arctan2(a[0], a[2])
        x = np.r_[p_err, tilt[:2], omega, w]
        selected = self.design.select(q1_eff)
        # Unloaded belts track the ground speed under their would-be contact point.
        e = Rz @ (Rf @ np.array([0, 1., 0]))                         # belt travel = shaft axis
        s_match = -float(e @ (Rz @ self._carrier_contact_velocity()))
        u = np.zeros(5)
        if selected[0] == 'shell':
            tau = -selected[1] @ x
            self.belt[:] = s_match
            self.mode_log.append(0)
        else:
            K, side = selected[1], selected[2]
            idx = 0 if side == 1 else 1                              # q1=pi -> belt A down
            if self.mode_log and self.mode_log[-1] != 1 + idx:
                self.belt[idx] = s_match                             # bumpless entry
            out = -K @ np.r_[x, self.belt[idx]]
            tau = out[:3]
            self.belt[idx] = np.clip(self.belt[idx] + self.plant.dt * out[3], -.3, .3)
            self.belt[1 - idx] = 0.
            self.mode_log.append(1 + idx)
        u[:3] = [tau[0], tau[1], -tau[2]]
        u[3:] = self.belt if self.belt_enabled else 0.
        return u


class DHBlendAdapter(DHControllerAdapter):
    """v3: shell and belt laws blended by the true polar angle of the shell axis
    (includes lateral tilt), instead of a hard switch on shaft phase."""

    def command(self):
        x, q1_eff, a_world, s_match = self.measure()
        polar = np.arccos(min(1., abs(a_world[2])))
        wgt = self.design.belt_weight(polar)
        idx = 0 if a_world[2] < 0 else 1                      # shell A axis down -> belt A loaded
        tau = np.zeros(3)
        if wgt < 1:
            tau += (1 - wgt) * (-self.design.shell_gain(q1_eff) @ x)
        if wgt > 0:
            K = self.design.belt_gains[1 if idx == 0 else 0]
            out = -K @ np.r_[x, self.belt[idx]]
            tau += wgt * out[:3]
            self.belt_request = self.belt[idx] + self.plant.dt * out[3]
            stepped = np.clip(self.belt_request, -.3, .3)
            self.belt[idx] = (1 - wgt) * s_match + wgt * stepped
        else:
            self.belt[idx] = s_match
            self.belt_request = s_match
        self.belt[1 - idx] = (1 - wgt) * s_match
        self.mode_log.append(0 if wgt < .5 else 1 + idx)
        self._last = (x, wgt, a_world)
        u = np.zeros(5)
        u[:3] = [tau[0], tau[1], -tau[2]]
        u[3:] = self.belt if self.belt_enabled else 0.
        return u


class DHYawAlignAdapter(DHBlendAdapter):
    """v4 = v3 + nonlinear yaw-align supervisor.

    Near a pole the only lateral actuator is the belt. If it is unavailable or
    saturated, turn the platform with an equal shell torque pair (at the pole both
    shell axes are vertical, so their reaction is pure yaw) until the lean direction
    lies along the heading x axis, where the shaft LQR can roll under it."""
    KP, KD, TAU_MAX, LEAN_MIN = 3.0, 0.4, 1.2, np.radians(1.5)

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.deficit = 0.
        self.belt_request = 0.
        self.target_yaw = None            # latched once per episode: no left/right chatter

    POLE_KEEPOUT = np.radians(30.)

    def measure(self):
        """With a belt fault, staying off the pole outranks returning to the anchor:
        the fore-aft position error becomes 'roll away from the pole' inside the keep-out."""
        x, q1_eff, a_world, s_match = super().measure()
        if not self.belt_enabled:
            q = np.mod(q1_eff, np.pi)
            dist = min(q, np.pi - q)
            if dist < self.POLE_KEEPOUT:
                if getattr(self, 'away', None) is None:      # latch: q1 = pi +/- eps must not chatter
                    self.away = 1. if q < np.pi / 2 else -1.  # +x rolling increases q1
                x[0] = -self.away * self.design.geo.R * (self.POLE_KEEPOUT - dist)
            else:
                self.away = None
        return x, q1_eff, a_world, s_match

    def command(self):
        u = super().command()
        x, wgt, a_world = self._last
        saturated = self.belt_enabled and abs(self.belt_request) >= .3 - 1e-9   # a faulted belt's request is meaningless
        # Only deep on the cap has lateral authority really gone; at the cap edge the shells still act.
        now = float(wgt >= .9 and (not self.belt_enabled or saturated))
        self.deficit = max(now, self.deficit - self.plant.dt / .3)      # hold ~0.3 s after recovery
        tx, ty = x[2], x[3]
        if self.deficit <= 0 or abs(a_world[2]) < .5:
            self.target_yaw = None
            return u
        Rf = quat_to_matrix(self.plant.data.qpos[3:7])
        yaw = np.arctan2(Rf[1, 0], Rf[0, 0])
        if self.target_yaw is None:
            if np.hypot(tx, ty) >= self.LEAN_MIN:
                lean_dir = np.arctan2(-tx, ty)                           # heading-frame lean direction
                delta = (lean_dir + np.pi / 2) % np.pi - np.pi / 2       # nearest of +x / -x
            elif saturated:
                # Belt saturated before the lean shows: the uncorrectable motion is along the
                # belt (heading y). Turn 90 deg, in the direction the platform already yaws.
                delta = np.pi / 2 * (1. if x[6] >= 0 else -1.)
            else:
                return u
            self.target_yaw = yaw + delta
        err = (self.target_yaw - yaw + np.pi) % (2 * np.pi) - np.pi
        torque = np.clip(self.KP * err - self.KD * x[6], -self.TAU_MAX, self.TAU_MAX)
        # carrier reaction about vertical = -(tauA + tauB) * a_z (both MuJoCo shell axes = a)
        each = -torque / (2 * a_world[2])
        g = self.deficit
        u[1] = (1 - g) * u[1] + g * each
        u[2] = (1 - g) * u[2] + g * each
        return u
