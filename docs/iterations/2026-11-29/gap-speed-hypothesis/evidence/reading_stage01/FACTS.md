# I-106 — what the saved gap runs say about speed

**Low actual speed is real, but the logs do not establish “the motor is simply too slow.” A faster approach remains untested.** This is a saved-data audit, not another physical experiment or a new controller.

The native robot is already moving at **34.993 mm/s** at27.900s, faster than the desired24.500mm/s. By28.115s it slows to0.785mm/s while the desired speed stays24.578mm/s. The normal hold changes fromOFF toON near that transition. This chronology does not separate impact/friction from control as the cause of the initial slowdown. The earlier I-94 causal probe shows that the hold rule and its downstream balance response affect how long it remains stuck.

At35.4s, the native desired speed is21.478mm/s and actual speed is0.000120mm/s. Its joint-rate references are[+0.1684,−0.0753,−0.0788]rad/s, versus measured[−0.00386,+0.01115,+0.01115]rad/s. The controller asks for movement; actual motion does not follow it. These joint rates are kinematic references, not direct XY forces or guaranteed achievable body speed.

The preceding held motor torques are[.03128,.05824,.21914]Nm, and the new commands are[.03132,.05824,.21902]Nm against[1.5,.6,.6]Nm caps. Those new commands use only[2.09%,9.71%,36.50%]of the caps. Native has **zero clipping in the45s prefix**. Raising a cap alone would not change this same-state unsaturated command. Unused scalar torque capacity does not guarantee useful travel authority while maintaining balance and transferring support.

Both rims really carry load at35.4s: last-solve normal pressures[3.165,14.974]N; inferred loads[3.141,14.957]N. Belt loads and belt commands are zero. Native axial normal hold isON. Thus this gap example does not demonstrate a belt-sideways drive or a gross missed loaded rim. It also does not prove that every equivalent contact/load estimate is sufficient for the full3D transfer.

## Same planned speed and caps, different transfer/balance rules

All five saved runs have **exactly identical planned XYvelocity and path**. Their20–27.9s actual speed statistics are also identical: none is a faster-entry experiment.

| Saved branch | Change | Longest sampled low-motion span,25–40s | Whole45s clipping |
|---|---|---:|---:|
| N | Original native baseline |10.285s|0s|
| R94 | Release moving rim-normal hold |1.155s|.380s|
| G95 | Bounded posture/load-transfer cue |2.815s|.310s|
| E97 | Small extra torque after the stall begins |10.205s|0s|
| H99 | Posture cue + coordinated control normal |2.865s|0s|

These branches have different later states and some have documented regressions. They are not ranked here as newly accepted controllers. Faster escape with an unchanged planned speed/cap shows that normal/posture/load-transfer control matters. It does **not** isolate a pure speed effect.

The E97 extra pulse is delivered **after** the robot is already stuck. At29s the extra shaft torque is+.11837Nm, while E's native command differs from N by−.12506Nm, leaving an applied difference of−.00669Nm. At30s the corresponding values are+.09637,−.10479 and−.00841Nm. The unchanged balance response largely offsets this particular additive attempt. These are dependent closed-loop histories, not force-cause percentages. A larger coordinated command, a longer pulse and higher entry momentum remain different hypotheses.

## What remains worth testing

A clean next speed question is: **does a consistently retimed faster approach prevent the original controller entering the two-rim stall?** Change the approach profile before the slowdown, without simultaneously changing limits/normal/posture/gains. Measure the actual entry speed, support transfer, delay through the gap, path error, tilt and later recovery. Retiming must keep position and velocity references consistent; simply multiplying velocity while keeping the old timed position target creates another conflicting objective. No such trial has been run in this audit, and higher approach speed has not been rejected.

The plot uses the same physical clock, not progress alignment. Gray shading is the native sampled pause28.115–38.4s. State precedes the new command; pressure is the last solved sample. Exposure sums following held5ms grid intervals; span is last-minus-first sampled time. Neither claims exact continuous event duration.

Backend correction: the recorded summaries identify **Gazebo Harmonic(gz-sim8.10.0), DART6.19.5 via gz-physics7.5.0, ODE collision**. Older “Classic” prose is a label error, not a different simulation or changed data. Current installed package metadata agrees. Older closed records remain untouched.

[Numeric report](../completed_stage01/report.json) · [Plot](../completed_stage01/gap_speed_audit.png) · [Plot PDF](../completed_stage01/gap_speed_audit.pdf) · [Source registration](../registered_stage01/registration.json)
