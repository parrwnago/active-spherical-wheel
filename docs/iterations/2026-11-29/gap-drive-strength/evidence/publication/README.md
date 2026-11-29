# I-97 full-prefix comparison media

The fixed selection is physical0–45s from both original133s eight-path
recordings, at2×/20fps (451frames at exact100ms sourcepose spacing). Both
start at shaft+0.9rad/yaw158degrees, then free heading. There is no goalhold
in this prefix. The45s newcommand is unheld and explicitly labelled.

The full-prefix selection was declared in the root task before launch.
The concrete media source/registration was frozen at2026-11-29
05:27:06.497UTC, after the native process launch at05:26:12.334UTC, and before
new outcome reads and the candidate E launch. This is a media-source timing
qualification; controller/protocol/evaluation freezes were prephysics.
[Registered source and selection](registered_stage01/registration.json) bytes
are preserved. No outcome-selected cuts or acceptance claim are introduced.

The candidate adds a separately logged bounded extra shaft/shell torque
before native synchronization/fade/clipping. The HUD distinguishes that NEW
extra from previous actually held motor/belt inputs. Native targets, normal
estimator/hold, gains and observer remain native rules. Physical pressures
are last-solve diagnostics, not force averages. Own-reference and saved-N
up-error scores are distinct.

Gazebo/DART supplies recorded states; MuJoCo displays those poses with dynamics
calls forbidden. A fixed shared world-up camera covers both full route
extents. [Completed full45s comparison video](completed_stage01/effort_native_vs_E_full45s_2x.mp4)
contains all451 exactsourceframes and decodes completely (22.55s).
Four encoded stills at28.4,35.4,42.2 and45s were visually reviewed; the
last45s newcommand is explicitly UNHELD. Both raw-model checks confirm
four rigid robot bodies and111 relevant robot geometries, and every
displayed clock matches its recorded source pose. See
[visual review](visual_review.json) and per-stage metadata/receipts.

Both scientific processes reached45s/9001rows without a reported physical
failure; N reproduces the original I91 prefix fields with the declared
shortened terminal-held mask. Completion is distinct from acceptance.
Synthetic/grid checks are display checks, not more physical experiments.
