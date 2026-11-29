"""Opt-in combined DH-preview controller (DHP-01); the default controller is unchanged.

A separate design lineage from ``offroad_control``: an analytic DH-model LQR
gain library with geometric balance references and quasi-static gravity
feedforward, damped rolling-reference allocation, a 120 ms constant-velocity
DH preview that chooses the incoming rim side near the equatorial gap, plus
three later layers -- free-shell-momentum heading hold, a shell traction guard
and slope graze avoidance. Design, evaluation and limitations:
docs/iterations/2026-11-28/dh-preview-controller/README.md.

The modules are ported from the TheSphere research repository with their
original names; module docstrings may cite that repository's campaign paths.
Behaviour is verified bit-identical to those campaigns (see the README).

Entry points: ``controller.DHPreviewOffroadController`` / ``bound_controller``
for ``offroad_experiments.run_offroad``; ``scripts/run-dh-preview-mobility.py``
runs the MuJoCo mobility cases against the native ``hardware`` controller.
"""
from .controller import DEFAULT_SETTINGS, DHPreviewOffroadController, RUN_PARAMS, bound_controller

__all__ = ['DEFAULT_SETTINGS', 'DHPreviewOffroadController', 'RUN_PARAMS', 'bound_controller']
