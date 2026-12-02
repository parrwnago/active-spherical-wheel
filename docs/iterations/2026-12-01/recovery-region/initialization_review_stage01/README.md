# I-117 independent initialization review

This is a static geometry/code review, not a simulated recovery trial. The
[report](geometry_report.json) and [executed source](verify-recovery-region.py)
cover all 324 requested roll/pitch starts before campaign execution.

At root height 0.12 m on a plane at z=0, every nominal-support/tilt combination
places its intended spherical patch tangent to the plane. Using the declared
Gazebo rim capsule endpoints/radius and the physical fork boxes, the minimum
rim clearance is **0.3276205 mm** and minimum fork clearance is **97.2450 mm**.
The roll/rate slice reuses a subset of these poses; changing initial velocity
does not alter geometric clearance at the requested start.

Initial rotations are `R_nominal @ Ry(pitch) @ Rx(roll)`. Nominal quaternions,
shaft angles and shell phases are taken from the original I-114 cache copied
for I-116. Cached MuJoCo equilibrium heights contain about 25–33.5 micrometres
of soft-contact compression; a zero-penetration Gazebo initialization must
instead use the declared tangent height.

Implementation requirements established by code inspection:

- Freeze the controller's ordinary/shaft-row anchor at −1 rad across starts.
  `OffroadController.reset(phase)` selects that anchor; it is not just a label
  for the physical starting phase. Set physical shaft phase in qpos separately.
- After the final physical reset, copy the measured state and previous applied
  input into the StateMirror, then reset the observer/controller. No solver
  contact should enter that controller initialization.
- MuJoCo free-joint angular velocity is expressed in the body frame. A body-x
  roll rate belongs in qvel[3]; GazeboPlant rotates it into world coordinates
  when sending the reset to Gazebo.
- Gazebo reset advances a 1 microsecond step with belts idle and contact
  penetration correction disabled. Preserve requested and returned initial
  states and quantify their discrepancy; returned state is not exactly the
  requested state.
- Geometric tangency does not guarantee a positive normal force in the first
  saved sample. Intended geometric support and measured loaded support are
  distinct fields; initial zero load alone is not an invalid geometry.
- Preserve physical fall detection separately from an upright but unsettled
  outcome. The ordinary offroad runner's 1 m tracking-departure cutoff is not
  a fall detector. Nonfinite states/process failures are invalid or incomplete.

This review does not certify the dynamic success of any start. The four
nominal holds must still run and pass their declared criteria before a full
recovery grid is launched.

Reproduce the static check from the repository root into a fresh directory:

```bash
.venv/bin/python scripts/verify-recovery-region.py \
  --output results/recovery_geometry_reproduction
```
