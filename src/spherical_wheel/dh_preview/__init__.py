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

Ground information (``ground=``): ``'map'`` reads the declared terrain map
(DHP-01); ``'native_estimate'`` uses no map, only the native hardware-mode
ground estimate on the state mirror (DHP-02, ground_estimate.py). Pass
``run_params(ground)`` to ``run_offroad`` so it hands over the matching plant.
"""
from .controller import (DEFAULT_SETTINGS, GROUND_SOURCES, RUN_PARAMS, RUN_PARAMS_MAP_FREE,
                         DHPreviewOffroadController, bound_controller, run_params)
from .ground_estimate import NativeGroundEstimate

__all__ = ['DEFAULT_SETTINGS', 'GROUND_SOURCES', 'RUN_PARAMS', 'RUN_PARAMS_MAP_FREE', 'DHPreviewOffroadController',
           'NativeGroundEstimate', 'bound_controller', 'run_params']
