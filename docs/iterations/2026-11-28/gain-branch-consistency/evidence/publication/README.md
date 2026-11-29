# I-96 fixed-window comparison media

The display source and selections were registered before reading the new
physical outcomes in [registered_stage02/registration.json](registered_stage02/registration.json).
This is an isolated time-gated gain-scheduling causal probe, not an accepted
controller or a default change. It uses the original full 133 s eight path,
shaft start +0.9 rad and initial yaw 158 degrees, then free heading.

Fixed selections are physical 100.5–106.5 s (121 frames at 1×/20 fps) and
123–133 s (201 frames at 1×/20 fps). The intervention applies at exact control
indices 20360 through 20839, representing [101.8,104.2) s. Frames are exact
recorded 5 ms poses at 50 ms spacing, with no interpolation or time alignment.
The last 133 s new command is explicitly unheld.

The two panels use the same fixed world-up camera covering the full recorded
route extents. Gazebo/DART produced the physical poses; MuJoCo displays them
with dynamics calls forbidden. Physical pressures are last-solve diagnostics,
not 5 ms interval averages. Previous held commands are shown separately from
the new control computation.

The candidate panel shows native and used gain roll coefficients, whether the
probe window is active, whether K actually differs, and whether the native
feedback treats support as touching. Actual own-reference up error and error
to the saved untreated native reference are distinct. Neither identifies a
causal contact or force error by itself. Native held-gain weights can differ
from current measured loads during an airborne interval.

Completed clips:

- [Event100.5–106.5 s,1×](event_stage01/eight_native_vs_S_event_1x.mp4)
- [Goalhold123–133 s,1×](goal_stage01/eight_native_vs_S_goal_1x.mp4)

All121 event frames and201 goal frames were decoded from the final MP4s.
Six encoded stills were visually reviewed; both raw-model geometry checks
passed, with four rigid bodies and111 relevant robot geometries. Source poses
and displayed clocks agree at each sampled frame. Receipts and camera/source
bindings are in each stage and [visual_review.json](visual_review.json).

Stage01 source/selection is preserved. Final stage02 only added an indirect
legacy metrics source binding and clarified “same reference rule”; selections
were unchanged and no new outcomes had been read. Stage03 is an explicit
input-path registration after the external interruption of the original S
attempt. It binds original completed N and exact-source retry S, preserving
the original failed campaign. Both final comparison processes reached133 s
with26601 rows, no physical failure and passed declared integrity checks. This
records completion, not controller acceptance.

Static grid checks and synthetic caption checks are in `contracts_stage01/`;
the same grid/boundary checks repeated for final v2 source are in
`contracts_stage02/`. These do not replay dynamics or count as physical
comparisons. The original N all79 fields match I91 exactly; S has a distinct
strict declared gain-change boundary, not unchanged native gain scheduling.
