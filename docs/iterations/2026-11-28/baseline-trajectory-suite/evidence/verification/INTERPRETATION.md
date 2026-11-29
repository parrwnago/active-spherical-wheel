# I-91 independent recording and performance check

All nine physical schedules complete. The fresh eight / −1 rad lead reproduces
all 79 historical I-82 B060 fields across 26,601 rows exactly. Current command,
prior-input, bounds, inferred-contact measurement boundary, single observer
update, native feedback and original gain-bank guards pass in every case.

The independent fixed screen passes only arc / +0.9 rad. Every final goal
position is within 13.245 mm, but final position alone does not establish a
stop. Seven cases fail the full-platform angular-speed requirement; only arc
/ +0.9 and eight / +0.9 meet that rotation band. The eight / +0.9 case still fails
moving tracking/speed/attitude criteria. Straight /−1 and arc /−1 also fail the
final XY-speed condition. Full per-case metrics and failures are in completed_stage01/report.json.

The primary rotation criterion is the norm of all three platform angular rates,
which is frame invariant. Historic world-Z-only settling is reported separately.
There is no desired yaw-angle requirement. These are prospective simulation
preferences, not hardware limits or a general stability certificate.

Provenance is mixed but explicit: the lead used the first frozen runner, then
exited 1 only in its final console receipt after valid physical outcome, parity
and artifact-manifest creation. The remaining eight used frozen stage02 with
only that console serialization fixed. The source diff changes no controller,
model, input bound or integration step; the actual lead exit 1 remains recorded.
The lead physics was reused, not rerun or falsely assigned exit 0.

The verifier's earlier source stage and seven overlapping contracts are retained;
the final eight-contract stage uses the correct I-91 design_bounds receipt key.
No numerical gate, physical record or failed result was changed after outcomes.
This verification performs no controller, observer or physics calls.
