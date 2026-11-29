"""Constrained rigid-body dynamics built from the DH kinematics.

Velocity vector nu = [v_O (3), omega_B (3, world), w (5)], 11 entries.
  M(z) nu_dot + h(z, nu) = S tau + J_c(z)^T lambda,   J_c(z) nu (+ e s) = 0
Every Jacobian column comes from the DH axes b_j and axis points o_j.
See docs/dynamics_formulation.md.
"""
from dataclasses import dataclass, field, replace
import numpy as np
from .kinematics import Parameters, axes, contact_map

G0 = 9.81
Q_HORIZONTAL = np.array([[1., 0, 0], [0, 0, 1], [0, -1, 0]])  # Rx(-90 deg): shaft along world +y


@dataclass
class MassModel:
    """Rigid-body properties. Defaults are the active-spherical-wheel repository's
    ASSUMED values (commit 41b8e2f), not measured or datasheet values."""
    platform_m: float = 1.2
    platform_com: float = 0.19108861704571561          # above sphere centre, platform frame z
    platform_I: np.ndarray = field(default_factory=lambda: np.diag(
        [0.00848236218221216, 0.0038092133193589565, 0.010100397289225821]))
    carrier_m: float = 0.36
    carrier_I_axis: float = 0.0019454257556334067      # about shaft axis b1
    carrier_I_shell_dir: float = 0.000295253333297982  # about shell axis direction
    carrier_I_third: float = 0.0019454257556334067
    shell_m: float = 0.15
    shell_com: float = 0.06049110921273916             # along own axis from O
    shell_I_axis: float = 0.0013135151
    shell_I_tr: float = 0.0007846113
    roller_m: float = 0.0                              # q3/q5 rollers (your DH); unknown
    roller_I_axis: float = 0.0
    roller_I_tr: float = 0.0
    # Planetary drive per hemisphere (CAD: assets/cad/assembly_components.json).
    # Sun on the shell axis, 3 planets at 75 mm, all at 20 mm from the equator plane.
    # Planet axes are fixed in the carrier; the ring is the shell. 0 density = no gears.
    gear_density: float = 0.0                          # kg/m^3; PLA solid = 1240
    gear_radius: float = 0.040                         # outer radius (80 mm OD), solid disc
    gear_thickness: float = 0.020
    gear_axial: float = 0.020                          # from the equator plane, along the shell axis
    planet_radius: float = 0.075                       # R_sun + R_planet
    n_planets: int = 3
    planet_ratio: float = 3.0                          # planet spin / shell spin (N_r/N_p, same sense)
    sun_ratio: float = -3.0                            # sun spin / shell spin (N_r/N_s, opposite sense)

    @property
    def gear_m(self):
        return self.gear_density * np.pi * self.gear_radius ** 2 * self.gear_thickness

    @property
    def gear_I_axis(self):
        return 0.5 * self.gear_m * self.gear_radius ** 2

    @property
    def gear_I_tr(self):
        return self.gear_m * (3 * self.gear_radius ** 2 + self.gear_thickness ** 2) / 12


def with_pla_gears(mass=None, infill=1.0):
    """Repository masses plus 8 PLA gears (solid by default; infill scales density)."""
    return replace(mass or MassModel(), gear_density=1240.0 * infill)


@dataclass
class Geometry:
    R: float = 0.12
    h: float = 0.07
    mount: np.ndarray = field(default_factory=lambda: Q_HORIZONTAL.copy())


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def rotvec_to_matrix(v):
    angle = np.linalg.norm(v)
    if angle < 1e-15:
        return np.eye(3)
    K = skew(np.asarray(v, float) / angle)
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def _axes_world(RB, q, geo):
    params = Parameters(geo.h, geo.R, base_rotation=RB @ geo.mount)
    bu, ou = axes(q, params, True)
    bl, ol = axes(q, params, False)
    b = {1: bu[:, 0], 2: bu[:, 1], 3: bu[:, 2], 4: bl[:, 1], 5: bl[:, 2]}
    o = {1: ou[:, 0], 2: ou[:, 1], 3: ou[:, 2], 4: ol[:, 1], 5: ol[:, 2]}
    return b, o, params


def bodies(RB, q, mass, geo):
    """(mass, COM rel. O, world inertia, translation joints, rotation terms) per body.

    Translation joints move the body's COM (unit rate). Rotation terms are
    (joint, ratio): the body's angular velocity gets ratio * b_joint * w_joint.
    For ordinary links the two coincide; a gear rides on the carrier (translation
    from q1 only) but spins at ratio * w_j about its shell's axis."""
    b, o, params = _axes_world(RB, q, geo)
    b1, b2, b4 = b[1], b[2], b[4]
    third = np.cross(b1, b2)
    def link(m, c, I, joints):
        return (m, c, I, joints, [(j, 1.0) for j in joints])

    def disc(m, Iax, Itr, axis):
        return Iax * np.outer(axis, axis) + Itr * (np.eye(3) - np.outer(axis, axis))

    out = [link(mass.platform_m, RB @ np.array([0, 0, mass.platform_com]), RB @ mass.platform_I @ RB.T, []),
           link(mass.carrier_m, np.zeros(3),
                mass.carrier_I_axis * np.outer(b1, b1) + mass.carrier_I_shell_dir * np.outer(b2, b2)
                + mass.carrier_I_third * np.outer(third, third), [1])]
    for axis, joint in ((b2, 2), (b4, 4)):
        out.append(link(mass.shell_m, mass.shell_com * axis,
                        disc(None, mass.shell_I_axis, mass.shell_I_tr, axis), [1, joint]))
    if mass.roller_m > 0:
        for axis, joint, parents in ((b[3], 3, [1, 2]), (b[5], 5, [1, 4])):
            out.append(link(mass.roller_m, o[joint],
                            disc(None, mass.roller_I_axis, mass.roller_I_tr, axis), parents + [joint]))
    if mass.gear_density > 0:
        mg, Iax, Itr = mass.gear_m, mass.gear_I_axis, mass.gear_I_tr
        for axis, joint in ((b2, 2), (b4, 4)):
            e1 = b1
            e2 = np.cross(b1, axis); e2 /= np.linalg.norm(e2)
            hub = mass.gear_axial * axis
            I = disc(None, Iax, Itr, axis)
            out.append((mg, hub, I, [1], [(1, 1.0), (joint, mass.sun_ratio)]))          # sun
            for k in range(mass.n_planets):
                phi = 2 * np.pi * k / mass.n_planets
                c = hub + mass.planet_radius * (np.cos(phi) * e1 + np.sin(phi) * e2)
                out.append((mg, c, I, [1], [(1, 1.0), (joint, mass.planet_ratio)]))   # planet
    return out, b, o, params


def body_jacobians(c, joints, b, o, rot=None):
    Jv = np.zeros((3, 11)); Jw = np.zeros((3, 11))
    Jv[:, :3] = np.eye(3); Jv[:, 3:6] = -skew(c); Jw[:, 3:6] = np.eye(3)
    for j in joints:
        Jv[:, 5 + j] = np.cross(b[j], c - o[j])
    for j, ratio in (rot if rot is not None else [(j, 1.0) for j in joints]):
        Jw[:, 5 + j] += ratio * b[j]
    return Jv, Jw


def dynamics_terms(RB, q, mode, mass=None, geo=None):
    """M (11x11), gravity generalized force f_g, S (11x5), J_c (3x11), belt direction e.

    mode: a kinematics.Mode value, or 'carrier_belt' (repository topology: belt
    module fixed to the carrier, surface speed s along the shaft axis b1).
    """
    mass = mass or MassModel(); geo = geo or Geometry()
    blist, b, o, params = bodies(RB, q, mass, geo)
    M = np.zeros((11, 11)); fg = np.zeros(11)
    for m, c, I, joints, rot in blist:
        Jv, Jw = body_jacobians(c, joints, b, o, rot)
        M += m * Jv.T @ Jv + Jw.T @ I @ Jw
        fg += Jv.T @ (m * np.array([0, 0, -G0]))
    S = np.vstack([np.zeros((6, 5)), np.eye(5)])
    r = -geo.R * params.plane_frame[:, 2]
    e = np.zeros(3)
    if mode == 'carrier_belt':
        H = np.zeros((3, 5)); H[:, 0] = -np.cross(b[1], r - o[1])
        e = b[1]
    else:
        H = contact_map(q, params, mode, r if 'roller' in str(mode) else None).full
    Jc = np.hstack([np.eye(3), -skew(r), -H])
    return M, fg, S, Jc, e


def _null_basis(Jc, joints):
    cols = [3, 4, 5] + [6 + j for j in joints]
    T = np.zeros((11, len(cols)))
    T[:3] = -Jc[:, cols]
    for k, col in enumerate(cols):
        T[col, k] = 1
    return T


def _body_jacobians(RB, q, mass, geo):
    blist, b, o, _ = bodies(RB, q, mass, geo)
    return [(m, c, I) + body_jacobians(c, joints, b, o, rot) for m, c, I, joints, rot in blist]


def reduced(c, mode, joints, mass=None, geo=None):
    """c = [platform rotation vector (3), q1..q5]. Independent velocities
    xi = [omega_B (3), w_joints]; v_O = T_v xi - e s from J_c nu + e s = 0.
    Returns M_r, f_r, B_r (joint torques), T, t_s (belt-speed column of nu)."""
    RB = rotvec_to_matrix(c[:3])
    M, fg, S, Jc, e = dynamics_terms(RB, np.asarray(c[3:], float), mode, mass, geo)
    T = _null_basis(Jc, joints)
    t_s = np.zeros(11); t_s[:3] = -e
    assert np.abs(Jc @ T).max() < 1e-12
    return T.T @ M @ T, T.T @ fg, T.T @ S[:, joints], T, t_s, M


def linearize_upright(q, mode, joints, mass=None, geo=None, eps=1e-6):
    """Continuous upright linearization.

    Configuration c = [rot (3), q_joints]; states x = [p_x, p_y, c, xi] (+ s for a belt mode).
    Inputs: joint torques (+ belt surface acceleration s_dot for 'carrier_belt').
    """
    q = np.asarray(q, float)
    n_c = 3 + len(joints)

    def fr(dc):
        qq = q.copy(); qq[joints] += dc[3:]
        return reduced(np.r_[dc[:3], qq], mode, joints, mass, geo)

    Mr, f0, Br, T, t_s, M = fr(np.zeros(n_c))
    K = np.column_stack([(fr(eps * ei)[1] - fr(-eps * ei)[1]) / (2 * eps) for ei in np.eye(n_c)])
    Minv = np.linalg.inv(Mr)
    belt = mode == 'carrier_belt'
    n = 2 + 2 * n_c + (1 if belt else 0)
    A = np.zeros((n, n)); B = np.zeros((n, len(joints) + (1 if belt else 0)))
    A[:2, 2 + n_c:2 + 2 * n_c] = T[:2]
    A[2:2 + n_c, 2 + n_c:2 + 2 * n_c] = np.eye(n_c)
    A[2 + n_c:2 + 2 * n_c, 2:2 + n_c] = Minv @ K
    B[2 + n_c:2 + 2 * n_c, :len(joints)] = Minv @ Br
    if belt:
        # nu = T xi + t_s s  =>  M_r xi_dot = ... - T^T M t_s s_dot ; p_dot gets t_s s.
        A[:2, -1] = t_s[:2]
        B[2 + n_c:2 + 2 * n_c, -1] = -Minv @ (T.T @ M @ t_s)
        B[-1, -1] = 1.
    return A, B


def velocity_terms(RB, q, xi, mode, joints, mass=None, geo=None, eps=1e-6):
    """Reduced velocity-product force h_r(z, xi) (Coriolis, centrifugal, gyroscopic), Kane/Newton-Euler:
      h_r = T^T sum_i [ Jv_i^T m_i (Jv_i Tdot xi + Jvdot_i nu)
                       + Jw_i^T (I_i (Jw_i Tdot xi + Jwdot_i nu) + w_i x I_i w_i) ],   nu = T xi.
    Tdot and Jdot are central differences along the motion (R_B <- exp(omega_B dt) R_B, q <- q + w dt).
    Shell modes only (no belt speed)."""
    T, _, nu_dot0, h_full, M = _motion_terms(RB, q, xi, mode, joints, mass, geo, eps)
    return T.T @ (M @ nu_dot0 + h_full)


def _motion_terms(RB, q, xi, mode, joints, mass=None, geo=None, eps=1e-6):
    """(T, nu, Tdot xi, h_full, M): h_full = sum_i [Jv^T m Jvdot nu + Jw^T (I Jwdot nu + w x I w)],
    the unreduced 11-vector velocity force; M is the unreduced mass matrix."""
    mass = mass or MassModel(); geo = geo or Geometry()
    q = np.asarray(q, float); joints = list(joints)

    def at(R, qq):
        return _null_basis(dynamics_terms(R, qq, mode, mass, geo)[3], joints), _body_jacobians(R, qq, mass, geo)

    T, bl = at(RB, q)
    nu = T @ xi
    Tp, blp = at(rotvec_to_matrix(nu[3:6] * eps) @ RB, q + nu[6:] * eps)
    Tm, blm = at(rotvec_to_matrix(-nu[3:6] * eps) @ RB, q - nu[6:] * eps)
    nu_dot0 = (Tp - Tm) @ xi / (2 * eps)                    # nu_dot at xi_dot = 0
    h, M = np.zeros(11), np.zeros((11, 11))
    for (m, _, I, Jv, Jw), p, n in zip(bl, blp, blm):
        w = Jw @ nu
        h += m * Jv.T @ ((p[3] - n[3]) @ nu / (2 * eps)) + Jw.T @ (I @ ((p[4] - n[4]) @ nu / (2 * eps)) + np.cross(w, I @ w))
        M += m * Jv.T @ Jv + Jw.T @ I @ Jw
    return T, nu, nu_dot0, h, M


def contact_force(x, tau, mode='upper_hemisphere', joints=(0, 1, 3), mass=None, geo=None):
    """Ground force lambda (world frame, on the robot at C) implied by the no-slip model:
    J_c^T lambda = M nu_dot + h - f_g - S tau, with nu_dot = T xi_dot + Tdot xi."""
    joints = list(joints)
    _, c, q, xi = split_state(np.asarray(x, float), joints)
    RB = rotvec_to_matrix(c)
    _, fg, S, Jc, _ = dynamics_terms(RB, q, mode, mass, geo)
    T, _, nu_dot0, h_full, M = _motion_terms(RB, q, xi, mode, joints, mass, geo)
    Sj = S[:, joints] @ np.asarray(tau, float)
    xi_dot = np.linalg.solve(T.T @ M @ T, T.T @ (fg + Sj - M @ nu_dot0 - h_full))
    resid = M @ (T @ xi_dot + nu_dot0) + h_full - fg - Sj
    lam = np.linalg.lstsq(Jc.T, resid, rcond=None)[0]
    assert np.abs(Jc.T @ lam - resid).max() < 1e-8 * max(1., np.abs(resid).max())
    return lam


def rotvec_rate(c, omega):
    """c_dot for a rotation vector c given world angular velocity omega (inverse left Jacobian)."""
    th = np.linalg.norm(c); K = skew(c)
    k = 1 / 12 if th < 1e-6 else (1 - th * np.sin(th) / (2 * (1 - np.cos(th)))) / th ** 2
    return omega - 0.5 * K @ omega + k * K @ K @ omega


def split_state(x, joints):
    """x = [p_x, p_y, c (3), q_joints, omega_B (3), w_joints] -> (p, c, q (5), xi)."""
    n = len(joints)
    q = np.zeros(5); q[list(joints)] = x[5:5 + n]
    return x[:2], x[2:5], q, x[5 + n:]


def state_derivative(x, tau, mode='upper_hemisphere', joints=(0, 1, 3), mass=None, geo=None,
                     velocity=True):
    """Nonlinear x_dot = f(x, u) for one contact mode (shell modes; no belt).
      kinematic half:  p_dot = T[:2] xi,  c_dot = J_l(c)^-1 omega_B,  q_dot = w
      dynamic half:    M_r xi_dot = f_r + B_r tau - h_r
    velocity=False drops h_r (what the upright linearization sees)."""
    joints = list(joints)
    _, c, q, xi = split_state(np.asarray(x, float), joints)
    Mr, fr, Br, T, _, _ = reduced(np.r_[c, q], mode, joints, mass, geo)
    rhs = fr + Br @ np.asarray(tau, float)
    if velocity:
        rhs = rhs - velocity_terms(rotvec_to_matrix(c), q, xi, mode, joints, mass, geo)
    return np.r_[(T @ xi)[:2], rotvec_rate(c, xi[:3]), xi[3:], np.linalg.solve(Mr, rhs)]


def energy(x, mode='upper_hemisphere', joints=(0, 1, 3), mass=None, geo=None):
    """Kinetic + gravitational potential (sphere-centre height is constant on flat ground)."""
    mass = mass or MassModel(); geo = geo or Geometry(); joints = list(joints)
    _, c, q, xi = split_state(np.asarray(x, float), joints)
    RB = rotvec_to_matrix(c)
    M, _, _, Jc, _ = dynamics_terms(RB, q, mode, mass, geo)
    nu = _null_basis(Jc, joints) @ xi
    return 0.5 * nu @ M @ nu + sum(m * G0 * cc[2] for m, cc, *_ in bodies(RB, q, mass, geo)[0])
