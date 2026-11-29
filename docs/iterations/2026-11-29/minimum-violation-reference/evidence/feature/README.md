# I-102 — minimum-violation fallback for original R

Keep the original R reference limiter and its20/s scale-recovery rule whenever
its scalar box-feasibility interval exists. Only when no scalar can satisfy
all current input limits, replace the old `alpha=1` native fallback with the
alpha in[0,1] minimizing the maximum normalized requested input. Among minima,
choose the largest alpha. Exact finite endpoint/intersection enumeration
solves this convex piecewise-linear scalar problem; no tuning grid is used.

The changed fallback retains `feasible_scalar_exists=False` for the absent
interval. Its projected-command feasibility field keeps the original actual
within-box tolerance-check meaning; a separate flag says the fallback optimum
is not a feasibility certificate. It can reduce a request
from15times a bound to2times a bound while still needing physical clipping.
Because alpha1 is a candidate, the normalized request cannot be worse than the
old native fallback, to arithmetic tolerance. That does not prove better
balance, attainable motion, or lower acceleration. The new fallback chooses
its optimum before considering scale recovery and logs that priority and any
actual upward recovery override. Its changed scale also affects subsequent
recovery under the original formula.

Actual joint-rate references, held references and nominal integration retain
old R's mutation scope. The original adapter is loaded privately and only its
limiter-class binding changes. Original gains, measured damping, support and
rolling feedforward, observer/normal/contacts and physical caps stay unchanged.
Incoming preparation, fade and final clipping remain live. This is not the
command-only rewrite examined and rejected as equivalent in I101.

The registered saved-R shadow audit found19 old infeasible rows, with18
nontrivial minimax improvements and no changed fallback driven only by tiny
objective merit. Independent epigraph LP matches all19 and32 fixed-seed
synthetic validation cases. These are algebra on saved R states, not new robot
trajectories. Root authorizes any N/R/M physical experiment only after its
protocol/criteria are frozen; none was launched by this feature implementation.

Final focused feature invocation has20 cases (14 pure-envelope cases plus6
limiter/composition cases), not the repository suite. The earlier14-case run
overlaps and is not added. Core source/defaults are not edited.
