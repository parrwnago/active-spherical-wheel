"""Map-free ground information: the native hardware-mode estimate, reused unchanged.

The DH-preview controller needs one piece of ground information: the ground
normal at the support (plus, at the equatorial rims, which rim edges can
touch). In map mode it reads the declared terrain map. On a real robot the
terrain is not known in advance, so ``NativeGroundEstimate`` supplies the same
quantities from the estimator that the native ``hardware`` mode already uses:

  MomentumObserver   external wrench from measured motion and applied inputs
  SupportLocator     which surface carries the load, and where
  ContactEstimator   filtered intrinsic normal, load fraction, friction

The objects belong to a private ``OffroadController`` in ``hardware`` mode that
is built on the same ``StateMirror`` (state and applied inputs only; no
contacts, no ground). Only its estimation sequence runs. That sequence repeats
the ``hardware`` branch of ``OffroadController.command`` line for line, and a
test checks that it reproduces native's own estimate bit for bit. Its command
is never computed.

A plant that carries a ``ground_estimate`` attribute is in map-free mode:
``terrain_normal`` returns the estimate, rim clearances assume the lowest rim
point is in contact, and the private prediction clone holds no terrain.
With ``rollouts=True`` (map-free sampling) that clone can be integrated:
its floor is the estimated plane and friction, held over each roll-out.
"""
import numpy as np

from ..contact_sensing import measure_records


class NativeGroundEstimate:
    """One estimate per control interval, from the native estimator objects.

    ``rollouts``: the controller's private clone must support physical
    roll-outs (map-free sampling); otherwise it is never integrated.
    """
    def __init__(self, shadow, rollouts=False):
        if getattr(shadow.plant, 'terrain', None) is not None or shadow.locator is None:
            raise ValueError('Build the shadow in hardware mode on a StateMirror (no terrain, no contacts)')
        self.shadow, self.rollouts = shadow, bool(rollouts)
        self.normal = np.array([0., 0., 1.])
        self.estimate = self.sensed = None

    def reset(self, phase=None):
        """Start from the static wrench of the current (mirrored) state, as native does."""
        self.shadow.reset(phase)
        estimator = self.shadow.estimator
        self.normal = estimator.normal.copy()
        self.estimate = dict(normal=self.normal.copy(), raw_normal=None, load_fraction=float(estimator.load_fraction),
                             raw_load_fraction=float(estimator.load_fraction), friction=float(estimator.friction),
                             sliding=False, loaded=True)

    def update(self):
        """Advance once, after the mirror has followed the robot and before the controller runs."""
        shadow = self.shadow
        plant, data = shadow.plant, shadow.plant.data
        # As OffroadController.command (hardware branch): nothing solved is read.
        shadow.observer.update(data.qpos, data.qvel, plant.last_input, data.time)
        sensed = shadow.observer.measurement(shadow.radius)
        records = shadow.locator.records(data, *shadow.observer.wrench())
        measurement = measure_records(plant, records)
        sensed.update(slip_velocity_m_s=measurement['slip_velocity_m_s'],
                      slip_speed_m_s=measurement['slip_speed_m_s'])
        rim = shadow._rim_support(measurement['loads_N']) if shadow.params.rim_aware else (None, False)
        self.estimate = shadow.estimator.update(sensed, plant.dt, *rim)
        self.normal = self.estimate['normal']
        self.sensed = sensed  # logged as the run's observer columns, as native does
        return self.estimate
