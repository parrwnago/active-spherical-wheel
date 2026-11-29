"""Isolated estimator factors and a matched sampler switch.

These are experimental adapters for the frozen native 3R + ideal-belt model.
The estimator factorial keeps geometry/height eligibility fixed and changes
only the localization normal prior and the share rule. It is NOT a sensor-only
state estimator. The optional sampler retains the original inner controller.
"""
from __future__ import annotations

import numpy as np

from .dh_support_estimation import GeometricSupport


class FactorialGeometricSupport:
    """2x2 localization-normal / rim-share ablation with common geometry.

    ``raw/wrench`` is not identical to the native locator: all four arms use
    GeometricSupport's height eligibility. Native is a separate fifth arm.
    ``filtered/static`` calls the historical DH-filtered implementation exactly.
    Wrench sharing is an axial lever rule, not a dynamic multi-contact solve.
    """

    def __init__(self, native, frames, normal_getter, *, normal_source="filtered",
                 share_source="static", height_tolerance_m=.0005):
        if normal_source not in ("raw", "filtered") or share_source not in ("wrench", "static"):
            raise ValueError("Unknown estimator factor")
        self.native, self.frames = native, frames
        self.normal_getter = normal_getter
        self.normal_source, self.share_source = normal_source, share_source
        self._raw_normal = None
        self.geometry = GeometricSupport(native, frames, self._normal,
                                         height_tolerance_m=height_tolerance_m)

    def _normal(self):
        return self._raw_normal if self.normal_source == "raw" else self.normal_getter()

    def records(self, data, force, moment):
        from spherical_wheel.contact_sensing import intrinsic_normal

        self._raw_normal = intrinsic_normal(force, moment, self.native.radius)
        if self.normal_source == "raw" and self._raw_normal is None:
            return []
        records = self.geometry.records(data, force, moment)
        if self.share_source == "static" or len(records) != 2:
            return records
        # Common candidate geometry/eligibility. Only relative loads change.
        # If raw wrench cannot define a direction, use the normal prior rather
        # than invent a new contact. Such cases remain recorded by the observer.
        raw = self._raw_normal if self._raw_normal is not None else self._normal()
        fk = self.frames.evaluate(data.qpos)
        axis, centre = fk["shell_axis"], fk["centre"]
        xs = np.array([axis @ (record["pos"]-centre) for record in records])
        denominator = xs[0]-xs[1]
        if abs(denominator) < 1e-12:
            raise ValueError("Coincident rim hypotheses cannot define a lever share")
        target = float(axis @ (-self.native.radius*raw))
        share = float(np.clip((target-xs[1])/denominator, 0., 1.))
        normal = records[0]["normal"]
        force = np.asarray(force, float)
        total = float(normal @ force)
        tangent = float(np.linalg.norm(force-total*normal))
        for record, weight in zip(records, (share, 1.-share)):
            record.update(force=weight*force, normal_force=weight*total,
                          tangent_force_norm=weight*tangent)
        return [record for record in records if record["normal_force"] > 0.]


def optional_sampler_class():
    """Import the MuJoCo-dependent sampler only after the pinned runtime."""
    from .damped_capture_sampling import DampedCaptureSamplingDH

    class OptionalDampedCaptureSampling(DampedCaptureSamplingDH):
        def __init__(self, *args, sampling_enabled=True, **kwargs):
            self.sampling_enabled = bool(sampling_enabled)
            kwargs["phase_priority"] = True
            super().__init__(*args, **kwargs)

        def command(self):
            if self.sampling_enabled:
                return super().command()
            # The declared deterministic baseline is the existing neutral
            # support policy. Computed lean, feedback, rate limiting, terrain
            # knowledge and input bounds remain exactly the same.
            self.base.support_side = 0
            return self.base.command()

    return OptionalDampedCaptureSampling
