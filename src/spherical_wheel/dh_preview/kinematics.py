"""All vectors are world-frame; DH origin is conditionally identified with O."""
from dataclasses import dataclass, field
from enum import Enum
import numpy as np

class Mode(str, Enum):
    UPPER_HEMISPHERE = 'upper_hemisphere'
    LOWER_HEMISPHERE = 'lower_hemisphere'
    UPPER_ROLLER = 'upper_roller'
    LOWER_ROLLER = 'lower_roller'

@dataclass
class Parameters:
    h: float
    R: float
    base_rotation: np.ndarray = field(default_factory=lambda: np.eye(3))
    # Columns: plane tangent 1, tangent 2, outward ground normal.
    plane_frame: np.ndarray = field(default_factory=lambda: np.eye(3))

    def __post_init__(self):
        if self.h <= 0 or self.R <= 0:
            raise ValueError('h and R must be independently positive')
        for name in ('base_rotation', 'plane_frame'):
            a = np.asarray(getattr(self, name), dtype=float)
            if a.shape != (3, 3) or not np.allclose(a.T @ a, np.eye(3)) or not np.isclose(np.linalg.det(a), 1):
                raise ValueError(f'{name} must be a proper rotation')
            setattr(self, name, a)

def dh(a, alpha, d, theta):
    c, s = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([[c,-s*ca,s*sa,a*c], [s,c*ca,-c*sa,a*s],
                     [0,sa,ca,d], [0,0,0,1.]])

def chain(q, params, upper=True):
    q = np.asarray(q, dtype=float)
    if q.shape != (5,):
        raise ValueError('q must have five entries')
    sign = 1 if upper else -1
    second, third = (1, 2) if upper else (3, 4)
    t0 = np.eye(4)
    t0[:3,:3] = params.base_rotation
    t1 = t0 @ dh(0, sign*np.pi/2, 0, q[0])
    t2 = t1 @ dh(0, sign*np.pi/2, params.h, q[second]+sign*np.pi/2)
    t3 = t2 @ dh(0, 0, 0, q[third])
    return [t0, t1, t2, t3]

def axes(q, params, upper=True):
    """Joint axes are z_(i-1), never z_i, under standard DH."""
    ts = chain(q, params, upper)
    return np.column_stack([t[:3,2] for t in ts[:3]]), np.column_stack([t[:3,3] for t in ts[:3]])

def hemisphere_contact(params):
    """Conditional spherical support point; hemisphere membership not established."""
    return -params.R * params.plane_frame[:,2]

@dataclass
class ContactMap:
    G: np.ndarray
    full: np.ndarray
    normal: np.ndarray
    active: tuple

    def residual(self, w):
        """Material-point slip for planar center velocity G w, including normal."""
        w = np.asarray(w)
        # Joint contribution equals -full*w.
        return self._tangents @ (self.G @ w) - self.full @ w


def contact_map(q, params, mode, p_contact=None):
    """p_contact is world-frame C-O; rollers require external contact geometry.

    A planar map alone is valid only when normal @ w == 0.
    """
    mode = Mode(mode)
    upper = mode in (Mode.UPPER_HEMISPHERE, Mode.UPPER_ROLLER)
    roller = mode in (Mode.UPPER_ROLLER, Mode.LOWER_ROLLER)
    if p_contact is None:
        if roller:
            raise ValueError('Roller contact requires a supplied geometric support point')
        p_contact = hemisphere_contact(params)
    p = np.asarray(p_contact, dtype=float)
    if p.shape != (3,):
        raise ValueError('p_contact must be a three-vector')
    b, o = axes(q, params, upper)
    active = (0,1,2) if upper else (0,3,4)
    if not roller:
        active = active[:2]
    full = np.zeros((3,5))
    for k,j in enumerate(active):
        full[:,j] = -np.cross(b[:,k], p-o[:,k])
    result = ContactMap(params.plane_frame[:,:2].T @ full, full,
                        params.plane_frame[:,2] @ full, active)
    result._tangents = params.plane_frame[:,:2]
    return result


def map_derivative(q, w, params, mode, contact_function=None, step=1e-6):
    """Directional derivative along q_dot=w, inside a smooth fixed mode.

    A roller callback must recompute the GEOMETRIC support point at each q.
    This differentiates the map, not the material-point velocity formula.
    """
    q, w = np.asarray(q,dtype=float), np.asarray(w,dtype=float)
    if q.shape != (5,) or w.shape != (5,):
        raise ValueError('q and w must have five entries')
    if step <= 0:
        raise ValueError('step must be positive')
    delta = step / max(1., np.linalg.norm(w))
    def evaluate(q_at):
        p = None if contact_function is None else contact_function(q_at)
        return contact_map(q_at, params, mode, p).G
    return (evaluate(q+delta*w)-evaluate(q-delta*w))/(2*delta)
