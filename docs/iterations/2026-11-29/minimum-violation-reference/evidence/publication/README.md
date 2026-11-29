# I-102 fixed three-way comparison

- [Full0–45s at2×](full_stage03/straight_N_R_M_full_2x.mp4),451frames.
- [Fixed20–33s event at1×](event_stage02/straight_N_R_M_event_1x.mp4),261frames.

Fresh N is native baseline, R is the original reference limiter, and M changes only its infeasible scalar fallback. Actual goal hold35–45s remains in the full video. All712frames decode; all three geometry checks pass with4robot bodies/111geoms and exact source clocks. The final45s newly emitted command is UNHELD;33s event endpoint still has a recorded following hold. No dynamics were integrated for display.

The original fixed selection predates new array reads. Display implementation was separately registered around closure, before its own new array reads, not claimed prephysics. Encoded QA found a cloned header incorrectly labelled initialshaft+0.9rad; actual case is-1.0rad. The corrected source changes only that caption; all cuts, frames, poses, diagnostics and numeric reports remain unchanged. The original source and incorrect-caption videos remain local. The first full render also stopped with external interrupted-system-call(exit252); its exact retry completed before the caption correction. The unused source stage02 registration retained stale before-read wording; stage03 explicitly corrects that chronology.

Alpha/current infeasibility, raw/projected normalized command, actual raw/usedjointrefs, preceding applied inputs and last solved pressure are displayed separately. Alpha at the six actual M fallback rows is0; endpoint trajectory scales[1,1] do not describe those fallback rows. The scalar optimizer may still have peak>1 and require final clipping. Kinematic requests and simulator pressure do not establish physical causal percentages.

The movies retain all poorer local tracking and rotation behavior. MuJoCo is recorded-pose display only; Gazebo/DART supplied physical recordings. [Visual and clock QA](visual_review.json) binds final media; original attempts are preserved. This experiment did not pass all adoption criteria.
