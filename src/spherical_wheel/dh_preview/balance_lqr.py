"""Gain-scheduled balance LQR designed from the DH-derived analytical model.

Design (per contact mode, per floor-relative shaft phase q1):
  1. linearize_upright() -> continuous (A, B) from the DH Jacobians, mass model
     and contact constraint (``.dynamics`` in this package).
  2. Keep the states that matter for balance; drop cyclic coordinates
     (heading, shaft angle, shell material angles) which do not enter A.
  3. Scale by Bryson limits, discretize with zero-order hold at the control interval.
  4. Restrict to the reachable subspace (vertical angular momentum about the
     contact is conserved, so one combination is never controllable), then
     solve the discrete Riccati equation.
Shell mode uses shaft + two shell torques. Near a pole the loaded support is the
carrier-fixed belt (repository topology); its speed command is integrated from
an LQR acceleration input.

Controller state, all in the heading frame (yaw removed):
  [p_x, p_y, tilt_x, tilt_y, omega_x, omega_y, omega_z, w1, w2, w4 (, s)]
"""
from dataclasses import dataclass, field
import numpy as np
from scipy.linalg import expm, solve_discrete_are
from .dynamics import MassModel, Geometry, linearize_upright

JOINTS = [0, 1, 3]                     # q1 shaft, q2 shell A/upper, q4 shell B/lower
# full linearized state: [p(2), rot(3), q1, q2, q4, omega(3), w1, w2, w4 (, s)]
KEEP = [0, 1, 2, 3, 8, 9, 10, 11, 12, 13]
DROPPED = [4, 5, 6, 7]                 # heading, q1, q2, q4: cyclic at upright


@dataclass
class Weights:
    """Bryson-style limits: the size each quantity may reach before it costs as much as the rest."""
    position_m: float = 0.05
    tilt_rad: float = np.radians(1.0)
    tilt_rate_rad_s: float = 0.5
    yaw_rate_rad_s: float = 0.3
    shaft_rate_rad_s: float = 5.0
    shell_rate_rad_s: float = 30.0          # loaded shell
    free_shell_rate_rad_s: float = 2.0      # unloaded shell: keep it from acting as a yaw-producing reaction wheel
    belt_speed_m_s: float = 0.3
    torque_Nm: tuple = (1.5, 0.6, 0.6)
    belt_accel_m_s2: float = 3.0


def _shell_mode(q1):
    return 'upper_hemisphere' if np.cos(q1) < 0 else 'lower_hemisphere'


def _reachable_dlqr(Ad, Bd, Q, R, tol=1e-9):
    n = Ad.shape[0]
    blocks = [Bd]
    for _ in range(n - 1):
        blocks.append(Ad @ blocks[-1])
    U, s, _ = np.linalg.svd(np.hstack(blocks), full_matrices=True)
    rank = int(np.sum(s > s[0] * tol))
    T, Tn = U[:, :rank], U[:, rank:]
    if Tn.size:
        # Modes outside the reachable subspace must not grow.
        dropped = np.linalg.eigvals(Tn.T @ Ad @ Tn)
        if np.any(np.abs(dropped) > 1 + 1e-6):
            raise RuntimeError(f'unstabilizable mode {dropped}')
    Ar, Br = T.T @ Ad @ T, T.T @ Bd
    P = solve_discrete_are(Ar, Br, T.T @ Q @ T, R)
    Kr = np.linalg.solve(R + Br.T @ P @ Br, Br.T @ P @ Ar)
    return Kr @ T.T, rank


@dataclass
class AnalyticBalanceLQR:
    mass: MassModel = field(default_factory=MassModel)
    geo: Geometry = field(default_factory=Geometry)
    weights: Weights = field(default_factory=Weights)
    dt: float = 0.005
    cap_deg: float = 15.466            # polar aperture half-angle (repository CAD)
    grid_deg: float = 5.0

    def __post_init__(self):
        w = self.weights
        self._xmax = np.array([w.position_m] * 2 + [w.tilt_rad] * 2 + [w.tilt_rate_rad_s] * 2
                              + [w.yaw_rate_rad_s, w.shaft_rate_rad_s, w.shell_rate_rad_s, w.shell_rate_rad_s])
        cap = np.radians(self.cap_deg)
        grid = np.arange(cap, np.pi - cap + 1e-9, np.radians(self.grid_deg))
        grid = np.unique(np.r_[grid, np.pi - cap])
        self.shell_phases = np.r_[grid, grid + np.pi]          # both shell bands
        self.shell_gains = np.array([self._design(q, _shell_mode(q), belt=False)[0] for q in self.shell_phases])
        self.belt_gains = {0: self._design(0.0, 'carrier_belt', belt=True)[0],      # q1=0: belt B down
                           1: self._design(np.pi, 'carrier_belt', belt=True)[0]}    # q1=pi: belt A down
        self.diagnostics = {'shell_grid_deg': np.degrees(self.shell_phases).tolist()}

    def _design(self, q1, mode, belt):
        A, B = linearize_upright([q1, 0, 0, 0, 0], mode, JOINTS, self.mass, self.geo)
        assert np.abs(A[:, DROPPED]).max() < 1e-6, 'dropped coordinates must be cyclic'
        keep = KEEP + ([14] if belt else [])
        A, B = A[np.ix_(keep, keep)], B[keep]
        xmax = np.r_[self._xmax, [self.weights.belt_speed_m_s] if belt else []]
        xmax = xmax.copy()
        loaded = {'upper_hemisphere': [8], 'lower_hemisphere': [9]}.get(mode, [])
        for i in (8, 9):                      # w2, w4 positions within the kept state
            if i not in loaded:
                xmax[i] = self.weights.free_shell_rate_rad_s
        umax = np.r_[self.weights.torque_Nm, [self.weights.belt_accel_m_s2] if belt else []]
        As, Bs = A * xmax[None, :] / xmax[:, None], B * umax[None, :] / xmax[:, None]
        n, m = Bs.shape
        Z = expm(np.block([[As, Bs], [np.zeros((m, n + m))]]) * self.dt)
        Ad, Bd = Z[:n, :n], Z[:n, n:]
        Ks, rank = _reachable_dlqr(Ad, Bd, np.eye(n) * self.dt, np.eye(m) * self.dt)
        K = umax[:, None] * Ks / xmax[None, :]
        closed = np.linalg.eigvals(Ad - Bd @ Ks)
        return K, rank, float(np.abs(closed).max())

    def select(self, q1_eff):
        """Return ('shell', K) or ('belt', K, side) for the floor-relative shaft phase."""
        q = np.mod(q1_eff, 2 * np.pi)
        if abs(np.sin(q)) < np.sin(np.radians(self.cap_deg)):
            side = 1 if np.cos(q) < 0 else 0
            return 'belt', self.belt_gains[side], side
        # Interpolate within the band containing q (periodic in 2*pi).
        phases, gains = self.shell_phases, self.shell_gains
        band = phases < np.pi
        if q >= np.pi:
            band = ~band
        p, g = phases[band], gains[band]
        q = np.clip(q, p[0], p[-1])
        i = int(np.clip(np.searchsorted(p, q), 1, len(p) - 1))
        f = (q - p[i - 1]) / (p[i] - p[i - 1])
        return 'shell', (1 - f) * g[i - 1] + f * g[i], None

    # ---- v3: smooth geometric blending between shell and belt support ----
    def shell_gain(self, q1_eff):
        """Shell-band gain interpolated in phase; clamped to the band edge near a pole."""
        q = np.mod(q1_eff, 2 * np.pi)
        phases, gains = self.shell_phases, self.shell_gains
        band = phases < np.pi if q < np.pi else phases >= np.pi
        p, g = phases[band], gains[band]
        q = np.clip(q, p[0], p[-1])
        i = int(np.clip(np.searchsorted(p, q), 1, len(p) - 1))
        f = (q - p[i - 1]) / (p[i] - p[i - 1])
        return (1 - f) * g[i - 1] + f * g[i]

    def belt_weight(self, polar_angle_rad, half_band_deg=1.0):
        """Share of the belt law: 1 on the polar cap, 0 on the shell.

        The floor touches either the cap or the shell, never a mix, so any band puts
        the wrong law in charge somewhere: outside the cap the belt law wastes lateral
        authority (drift); inside it the shell law saturates an unloaded shell. The band
        is therefore only as wide as needed to remove command jumps: +/-1 deg about the
        cap boundary. polar_angle = true angle between shell axis and vertical."""
        cap, half = np.radians(self.cap_deg), np.radians(half_band_deg)
        s = np.clip((cap + half - polar_angle_rad) / (2 * half), 0., 1.)
        return s * s * (3 - 2 * s)
