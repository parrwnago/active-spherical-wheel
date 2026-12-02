# I-117: independent audit of the completed tilt grid

The [report](campaign_report.json) verifies all **321 completed records** from
the original 324-cell tilt grid: **299 settled**, **22 upright but unsettled**,
and no recorded physical falls. The other three cells remain invalid because
their worker processes exited with code 139 before a completed initialization
receipt or raw trajectory was written. No pending process is counted as invalid.

Every completed record passes independent checks of planned versus returned
initial state, fixed controller anchor, original design/operating limits,
source/input bindings, 5 ms sample clock, held-input alignment, clipping,
body/world angular-velocity frames and the four final-window scalar criteria.
Maximum initial qpos and qvel changes during the reset microstep are
2.925×10⁻¹¹ and 2.925×10⁻⁵ respectively. Each completed final window contains
401 samples. The [executed verifier](verify-recovery-region.py) is preserved.

These are checks of the same 321 recorded episodes, not new simulations or a
full repository test suite. The 18 zero-rate positions later shared with the
roll/rate grid must not be counted as additional unique physical trials.

The third process failure, belt A at roll +4 / pitch −8 degrees, has a
faulthandler stack at `Server(config)` in `bridge.py:71`. Like the recorded
shell-B failure, it occurred during Gazebo server construction before the
requested-state reset and controller creation. The first shell-A crash has
no traceback, so its exact native crash site remains unknown. See the
[three-attempt process review](../process_failure_review_stage02/report.json).
