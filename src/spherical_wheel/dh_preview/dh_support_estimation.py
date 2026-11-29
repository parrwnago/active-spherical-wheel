"""DH coordinate adapter and contact-localization ablations for the 3R+belt demo.

This is not a new five-motor physical model. The native demo has three
revolute joints and two carrier-fixed ideal belt speeds. Original DH q3/q5
are parked; DH frame translations to the roller references are NOT shell
joint origins. No solved contacts or MuJoCo body poses are read here.
"""
from __future__ import annotations

import numpy as np

from .kinematics import Parameters, chain, dh


Q_HORIZONTAL = np.array([[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]])


def quaternion_rotation(quat):
    w, x, y, z = np.asarray(quat, float)/np.linalg.norm(quat)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


class NativeDHFrames:
    """Explicit frame conversion from the supplied standard DH table.

    q_DH=(shaft+pi/2, shell_A, 0, -shell_B, 0).
    The minus sign converts the lower DH joint's -x axis to native +x.
    h is an unused roller-reference distance, independently configurable.
    Only rotations are transferred to the coincident-centre native bodies.
    """

    def __init__(self, model, radius, h_reference_m=.07):
        # Import only for model names, never for run-time FK/contact data.
        import mujoco
        self.model, self.radius, self.h = model, radius, h_reference_m
        self.ids = {name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
                    for name in ('fork', 'carrier', 'shell_A', 'shell_B')}
        if min(self.ids.values()) < 0:
            raise ValueError('This adapter requires the native fork/carrier/two-shell model')
        self.du = dh(0., np.pi/2, 0., np.pi/2)[:3, :3]
        self.dl1 = dh(0., -np.pi/2, 0., np.pi/2)[:3, :3]
        self.dl2 = dh(0., -np.pi/2, 0., -np.pi/2)[:3, :3]
        self.pu = Q_HORIZONTAL@self.du
        self.pl = Q_HORIZONTAL@self.dl1
        self._q = None

    def evaluate(self, qpos):
        qpos = np.asarray(qpos, float)
        if self._q is not None and np.array_equal(qpos, self._q):
            return self._result
        base = quaternion_rotation(qpos[3:7])
        params = Parameters(h=self.h, R=self.radius, base_rotation=base@Q_HORIZONTAL)
        q = np.array([qpos[7]+np.pi/2, qpos[8], 0., -qpos[9], 0.])
        upper, lower = chain(q, params, True), chain(q, params, False)
        rotations = {self.ids['fork']: base,
                     self.ids['carrier']: upper[1][:3, :3]@self.pu.T,
                     self.ids['shell_A']: upper[2][:3, :3]@self.du.T@self.pu.T,
                     self.ids['shell_B']: lower[2][:3, :3]@self.dl2.T@self.pl.T}
        centre = qpos[:3].copy()
        mass = sum(self.model.body_mass[i] for i in rotations)
        com = centre+sum((self.model.body_mass[i]*(rot@self.model.body_ipos[i])
                         for i, rot in rotations.items()), start=np.zeros(3))/mass
        self._q = qpos.copy()
        self._result = dict(rotations=rotations, centre=centre, com=com,
                            shaft_axis=base[:, 1], shell_axis=rotations[self.ids['carrier']][:, 0])
        return self._result


def dh_locator(native, frames):
    """Same F/M inversion, band membership and lever rule; DH frame source only."""
    from spherical_wheel.contact_sensing import SupportLocator

    class DHLocator(SupportLocator):
        def _axis(self, data, patch):
            return frames.evaluate(data.qpos)['rotations'][patch['body']][:, 0]

        def locate(self, data, support):
            centre = frames.evaluate(data.qpos)['centre']
            for patch in self.patches:
                signed = patch['sign']*float(self._axis(data, patch)@support)
                if patch['lower']-1e-12 <= signed <= patch['upper']+1e-12:
                    return [(patch, 1., centre+support)]
            axis = self._axis(data, self.shells[0])
            axial = float(axis@support)
            radial = support-axial*axis
            size = np.linalg.norm(radial)
            direction = radial/size if size > 1e-12 else radial
            rims = [(p, p['sign']*p['lower']*float(self._axis(data, p)@axis)) for p in self.shells]
            (_, first), (_, second) = rims
            share = float(np.clip((axial-second)/(first-second), 0., 1.))
            return [(p, w, centre+x*axis+np.sqrt(max(self.radius**2-x*x, 0.))*direction)
                    for (p, x), w in zip(rims, (share, 1.-share)) if w > 0.]

    obj = DHLocator.__new__(DHLocator)
    obj.__dict__.update(native.__dict__)
    return obj


class GeometricSupport:
    """DH geometry + a declared normal prior + quasi-static vertical load split.

    This changes the estimator, not just coordinates. It discards the
    instantaneous moment when localizing supports. Shared momentum-observer
    force still gates contact and supplies the total force. Dynamic rim load
    sharing, flight and unknown terrain cannot be inferred from DH alone.
    """

    def __init__(self, native, frames, normal_getter, height_tolerance_m=.0005):
        self.native, self.frames, self.normal_getter = native, frames, normal_getter
        self.height_tolerance_m = float(height_tolerance_m)

    def records(self, data, force, moment):
        del moment
        f = np.asarray(force, float)
        n = np.asarray(self.normal_getter(), float).copy()
        n /= np.linalg.norm(n)
        load = float(n@f)
        if load < self.native.minimum_load_N:
            return []
        fk = self.frames.evaluate(data.qpos)
        a, R = fk['shell_axis'], self.native.radius
        support = -R*n
        axial = float(a@support)
        candidates = []
        for p in self.native.patches:
            signed = p['sign']*axial
            if p['lower']-1e-12 <= signed <= p['upper']+1e-12:
                candidates = [(p, 1., support)]
                break
        if not candidates:
            radial = -n+(n@a)*a
            radial /= max(np.linalg.norm(radial), 1e-15)
            rims = [(p, p['sign']*p['lower']*a+
                     np.sqrt(max(R*R-p['lower']**2, 0.))*radial) for p in self.native.shells]
            heights = np.array([n@r for _, r in rims])
            eligible = np.flatnonzero(heights <= heights.min()+self.height_tolerance_m)
            if len(eligible) == 1:
                p, r = rims[int(eligible[0])]
                candidates = [(p, 1., r)]
            else:
                (p1, r1), (p2, r2) = rims
                projected = fk['com']-fk['centre']
                # Vertical gravity-line intersection with the local prior plane.
                projected = projected.copy()
                if abs(n[2]) > 1e-8:
                    projected[2] += float(n@(r1-projected))/n[2]
                delta = r1-r2
                share = float(np.clip((projected-r2)@delta/(delta@delta), 0., 1.))
                candidates = [(p1, share, r1), (p2, 1.-share, r2)]
        tangential = float(np.linalg.norm(f-n*load))
        return [dict(name=p['name'], geom=p['geom'], body=p['body'],
                     pos=fk['centre']+r, normal=n.copy(), force=w*f,
                     normal_force=w*load, tangent_force_norm=w*tangential,
                     friction=self.native.friction) for p, w, r in candidates if w > 0.]


class RecordingLocator:
    def __init__(self, locator):
        self.inner, self.last = locator, []

    def records(self, *args):
        self.last = self.inner.records(*args)
        return self.last
