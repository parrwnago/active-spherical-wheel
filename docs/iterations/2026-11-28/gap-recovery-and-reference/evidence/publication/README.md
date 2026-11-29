# I-95 initial comparison movies

Status: both full 45 s comparisons are rendered and verified. Both full-window
selections were registered before new outcome arrays. Neither movie claims an
accepted controller or a complete solution.

- [Reference R full 0–45 s movie, 2×](reference_stage01/reference_native_vs_R_full45s_2x.mp4)
- [Gap G full 0–45 s movie, 2×](gap_stage01/gap_native_vs_G_full45s_2x.mp4)
- [Reference visual review](reference_visual_review.json)
- [Gap visual review](gap_visual_review.json)
- [Posthoc encoded stills around the reported 32.120 s acceleration peak](reference_peak_review_stage01/visual_review.json)
- [Posthoc G encoded peak views](gap_peak_review_stage01/visual_review.json)
- [G posture-offset / raw-target chronology](../gap/posthoc_motion_stage01/report.json)

Both comparisons use complete physical 0–45 s records at 2× playback:
451 frames, 20 fps, inclusive endpoints, each sampled at an exact recorded
5 ms pose. No interpolation, stabilized robot heading, progress realignment
or selected event cuts. Each pair uses one shared fixed world-up camera.

- Gap G: original eight +0.9 rad start, yaw 158°. Physical 45 s is still part
  of the original 133 s route, not a goal hold or full-route success.
- Reference R: original straight −1.0 rad start, yaw 113°. This includes the
  actual original 35–45 s goal hold. Finishing the schedule does not prove
  required arrival/balance/rotation settling.

The input and model hashes will be bound before reading arrays. MuJoCo is
display-only with dynamics APIs forbidden; geometry is compared with both
recorded raw robot models. Both panels are labelled experimental, not accepted.

Telemetry distinguishes actual used target, branch-local unmodified target,
and same-clock saved untreated native target. It also shows absolute tilt,
path/timed error, physical last-solve pressure and preceding held input. The
terminal 45 s command is explicitly UNHELD. Pressures are not force averages
over a complete controller interval and do not alone identify traction.

G's selected-rim index is 0 for shell A and 1 for shell B; the controller's
world-horizontal posture offset is shown separately from inferred loads.
R's “pre-sync feasible” flag describes its instantaneous scalar reference
projection before incoming-drive preparation, fade and final clipping. It is
not a proof of complete physical feasibility, bounded acceleration or stability.
The movie samples every 0.1 physical seconds, so individual 5 ms command peaks
remain in the reports rather than being represented by every video frame.

Source history is preserved: stage 01 prepares the renderer; before outcome
reads stage 02 improves caption spacing/status names, and stage 03 clarifies
that shaft angle identifies the initial start and feasibility is pre-sync.
The selected clocks, physics inputs and camera rule do not change. Use
`render_v4.py` and `registered_stage04/registration.json` for final rendering.
The first reference render attempt's pre-array input guard compared the actual
45.00000000000457 s horizon with exactly 45 s. Stage 04 uses the already-declared
1e−8 clock tolerance; no data, frame selection or physics changed. The failed
guard and previous sources remain preserved under reference_render_setup_stage01.
The original two static grid/caption checks are not added again when repeated
for later source text. One overly strict synthetic comparison of equivalent
floating grids failed; the corrected check validates exact recorded indices
with the registered clock tolerance. Both are retained under contracts_stage02.

No physical simulation is added by this media task. Exact frame decode,
selected encoded images, geometry, command timing, endpoint captions and source
integrity will be checked before closing each movie.

The reference movie decodes all 451 frames / 22.55 encoded seconds, with both
four-body / 111-geometry checks passing. Encoded 0, 20.6, 42.2 and 45 s views
were inspected, including the terminal UNHELD caption and actual goal hold.
After the root identified a failed acceleration gate at 32.120 s, separately
registered encoded stills at 32.1 and 32.2 s were extracted from the unchanged
full movie and inspected. These bracket the reported peak, not an interpolated
exact-peak pose. R's scale is 1.0000 at both sampled states; the pictures alone
must not attribute the event to an active scale change. This later decode
overlaps the original 451-frame QA and is not additional unique physical data.

The gap movie likewise decodes all 451 frames / 22.55 encoded seconds, with
matching four-body / 111-geometry models and exact clocks. Encoded 28.4, 35.4,
42.2 and 45 s views were inspected. A separately registered posthoc extraction
shows encoded 38.3, 41.0, 42.1 and 42.2 s states around reported physical peaks;
38.3, 42.1 and 42.2 were visually inspected. There is no interpolation to the
38.285, 42.130 or 42.180 s exact metric peaks. The complete original movie is
unchanged and already includes those periods.

The separate G chronology finds the posture mode returning at 31.190 s and
idle at 36.520 s, with last offset above 0.01° at 36.515 s. At maximum tilt
38.285 s its delivered offset is only 0.000407°, while the branch-local raw
native target is about 11.052°. During 41–42 s the offset is negligible but
native target and estimated normal still change rapidly. These facts distinguish
an active added posture command from later closed-loop history; they do not
prove which force or controller block caused the later motion.

[Final non-scene media/source manifest](final_manifest.json) binds the prepared
source stages, failed validation record, successful renders and subsequent
read-only reviews. Source snapshots are labelled by their actual stage; later
posthoc tools are not described as preregistered performance tests.
