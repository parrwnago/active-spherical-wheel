# I-88 independent result and limits

The independent reconstruction passes: **64 signal arrays, ten predicates,
1,562 numerical leaves and all 79 registered decisions** match the primary
report. The decision is **STOP_CANDIDATE**, with failures in the focus spatial
velocity peak and terminal world-Z spin. These checks overlap the primary
analysis and are not additional physical runs.

The final added reference peaks at 24.124 degrees/s and its sampled world-frame
slew at 150 degrees/s². The projection certificate maximum residual/bound is
5.01e-16. Reference frame, raw desired-up history, unchanged native angle rule,
nonangular references, native dropout cache and exact zero outside the window
all verify. A small component about the current desired up remains after rate
history is limited, peaking at 0.001247 rad/s. It is recorded rather than
incorrectly asserted to be zero; no carried actual-yaw derivative is supplied.

The source-only stage02 certificate correction preceded new-array reads.
External tangency can be a singleton where ordinary KKT constraint
qualification fails. The retained stage01 source/contracts are not executed on
these arrays. Stage02 uses a geometric near-singleton bound and ordinary KKT
elsewhere. Ten unique contracts include the earlier nine plus one tangency
case, not nineteen tests. This changed no policy, physics or scoring gate.

The [historical-context audit](context_completed_stage01/report.json) verifies
that I-87 R's stored metrics and rejected decision are unchanged and that only
N/S are fresh I-88 arms. The historical comparison is not a new third run.

S reaches durable path-motion recovery earlier than N and the rejected I-87 R,
and its local acceleration/speed burst is smaller than historical R's. Its
focus velocity peak and final spin still exceed the prospectively allowed
nonregression limits against N. This is partial progress and a remaining
tradeoff, not an accepted controller improvement or a unique explanation of
the original terrain/contact transient.

[Independent report](completed_stage01/report.json) ·
[Projection/frame method](METHOD.md).
