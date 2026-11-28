# I-88 independent verification method

This verifier executes no controller, observer, simulator integration or new
physical rollout. The immutable I-83 independent implementation reconstructs
path, motion, attitude and recovery arithmetic from the recorded states.
Canonical terminal statistics use the fixed 131–133 s window and existing
settling bands, with the newly prospective I-88 terminal-spin gate.

Policy verification independently reconstructs the raw minimal desired-up
rotation, rate cap, quintic target weight, nominal logical clock and actual-body
mapping. It verifies that native angles, nonangular references and cached rolling
references remain unchanged. Final rate history is checked across entry,
release and exact endpoint zero. The limit concerns the **world-frame angular
reference increment per sample**, not body-coordinate increments, physical
angular acceleration, motor torque slew or measured robot acceleration.

Each nontrivial final rate is tested as the unique Euclidean projection of the
raw target onto the acceleration ball and finite-horizon origin ball. Regular
cases use feasibility plus nonnegative KKT normal-cone multipliers; this does
not import or repeat the policy's sphere-intersection branch implementation.

At external tangency the lens is a singleton and ordinary KKT constraint
qualification fails. A source-only review caught this before any new array
reads. The initial `verify.py`, tests and stage01 freeze remain unchanged.
The canonical execution source is **verify_stage02.py**, declared in
`frozen_stage02_before_arrays.json`. It uses a geometric singleton/tiny-lens
certificate: for centre distance d, radii r/R and slack r+R-d, every feasible
point lies near R times the centre-axis unit vector. The declared conservative
enclosure bounds point-distance error without requiring invalid regular KKT.
Otherwise the regular certificate is retained.

Ten unique verifier contracts include the earlier nine plus the tangency case;
they are not an additive nineteen tests. No policy, physical run, canonical
score, threshold or acceptance gate changed with this source-only correction.

`verify_context.py` checks that rejected I-87 R metrics and decision remain
unchanged historical context and that the only fresh I-88 arms are N/S. It
adds no physical trial, new score or test count. The renderer uses recorded
Gazebo/DART poses, shared fixed cameras and the corrected registration/seal
metadata names. It performs no simulation dynamics.
