# I-117 recovery-map reduction

The analysis script reads the prospectively declared case manifest and the
saved state histories. It does not advance the simulator or change commands.
The fixed protocol uses a level Gazebo/DART plane, native N with the momentum
observer, a fixed −1 rad ordinary gain anchor, 0.6 m/s operating belt limits,
and the original 0.3 m/s gain-design templates. Gravity is **9.81 m/s²**,
the model's Earth-gravity setting; the poster's Mars terrain theme does not
make this a Mars-gravity recovery study. Starting support and root
tilt/rate are varied; the target remains the initial XY origin.

For each completed history, the reducer independently derives tilt from the
recorded quaternion, goal distance from root XY, horizontal speed from root
velocity and full angular speed from the norm of body-frame angular velocity.
It checks the logged tilt separately. A complete 10 s history has 2,001 rows
at 5 ms spacing; the fixed final [8,10] s window contains 401 rows. Floating
clock accumulation is tolerated, but missing or irregular samples are not.

**Settled** requires all four maxima over those 401 rows to be strictly below:
0.5 degrees tilt, 20 mm goal error, 20 mm/s horizontal speed and 0.05 rad/s
full angular speed. These are the frozen criteria, not thresholds selected
after observing the campaign. Joint speeds are reported separately and are
not silently added to or removed from this task/body settling definition.

The process and physical outcomes are kept distinct:

- **Settled:** complete valid history satisfying every final-window criterion.
- **Upright, unsettled:** complete valid history failing at least one criterion.
- **Fallen:** recorded fork/platform contact or the prospectively declared
  70 degree tilt stop. The report distinguishes these two physical indicators.
- **Invalid/incomplete:** a recorded exception, nonzero worker exit, missing or
  malformed required history, or an exited process without a completed result.
  A setup crash before recorded initialization is not a controlled recovery
  trial and cannot demonstrate a physical fall.
- **Pending/unresolved:** a setup directory exists but no completed summary or
  process completion/error record is yet available. It is not labeled a failed
  physical trial. Final campaign closure requires these entries to be resolved.
- **Not run:** no attempt/completion evidence was found for that declared start.

The main tilt views have 324 planned points. The two rate views have 162
positions, including 18 zero-rate starts shared exactly with the tilt views.
Thus 468 unique starts are planned. Do not add figure counts as independent
episodes. A diagnostic repeat after a setup failure remains a separate attempt
and does not silently fill the original campaign's gap.

The declared rate follow-up uses a separately frozen runner revision correcting
only the release-state validation tolerances. The original eight failed
nonzero-rate setup attempts remain in the history; they recorded zero control
rows. An explicit `--rate-campaign` selects the revised campaign for the 144
nonzero-rate starts, while all 324 tilt starts and 18 shared zero-rate positions
remain from the original campaign. The reducer verifies exact case/initial-state
equality and unchanged physical/controller protocol and native-source bindings.
The runner-source exception requires the separately preserved validator-only
code review. It cannot silently replace a prior controlled trajectory. Original
tilt startup failures remain gaps in the original map.

Each marker is a sampled start, with no interpolation between markers. The
optional largest all-settled centered square refers only to a complete set of
tested grid points. A missing/setup-failed point can make that square smaller;
that does not demonstrate a physical recovery limit. If all valid points in a
slice settle, report that no unsuccessful recovery boundary was observed in
the tested grid, with any setup gaps still shown.

The representative trace pair is explicitly selected after outcomes. Within
the shell-A tilt slice, select the upright-but-unsettled start with smallest
`roll² + pitch²`, then choose a nonzero settled start with nearest squared tilt
magnitude, followed by nearest roll/pitch coordinates. Case IDs break ties.
The selection receipt records the exact starts. This illustration reuses two
map episodes; it does not add trials or isolate a causal mechanism.

Every analysis stage uses a fresh output directory and preserves its executed
source and input hashes. The interim
[stage-02 reading correction](partial_after_setup_crash_stage02/READING_CORRECTION.md)
explains the earlier combination of one confirmed setup crash and eight still
active workers under an overly broad incomplete label. Original reports and
figures remain intact. The later pending category corrects that presentation.

Reproduce a reduction from the repository root into a fresh destination:

```bash
.venv/bin/python scripts/analyze-recovery-region.py \
  --campaign results/recovery_region_20261201/candidate_prepare_stage01 \
  --rate-campaign results/recovery_region_20261201/rate_prepare_stage02 \
  --output results/recovery_region_analysis_new
```

The original raw histories remain local at their bound paths. These are
finite-time, deterministic simulation slices, not a mathematical guarantee
over the full robot/observer state, every terrain, or every untested point.
