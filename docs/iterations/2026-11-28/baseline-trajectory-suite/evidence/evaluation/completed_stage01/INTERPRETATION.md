# I-91 fixed-baseline trajectory comparison

Decision: **LIMITATIONS_REMAIN**.

The controller and operating limits are fixed. These engineering bands are a prospective simulation demonstration screen; visual acceptability remains the user's decision. Heading direction is unconstrained, but the user requires physical rotation to stop. Primary settling uses the total platform angular-speed norm, not only world-Z spin.

| Case | Timed RMS / peak (mm) | Geometric RMS / peak (mm) | Final goal (mm) | Final total speed max (deg/s) | Position/balance stop | Required full stop | Result |
| --- | ---: | ---: | ---: | ---: | --- | --- | --- |
| eight_m100_N | 23.36 / 72.17 | 15.20 / 44.29 | 0.88 | 6.15 | True | False | LIMITATIONS_REMAIN |
| straight_m100_N | 43.30 / 154.75 | 39.53 / 151.01 | 8.00 | 16.96 | False | False | LIMITATIONS_REMAIN |
| straight_p030_N | 35.81 / 128.30 | 32.57 / 124.60 | 1.26 | 17.26 | True | False | LIMITATIONS_REMAIN |
| straight_p090_N | 29.35 / 88.51 | 18.32 / 59.72 | 2.13 | 16.74 | True | False | LIMITATIONS_REMAIN |
| arc_m100_N | 16.91 / 41.93 | 10.91 / 33.38 | 1.96 | 28.95 | False | False | LIMITATIONS_REMAIN |
| arc_p030_N | 13.62 / 31.66 | 7.75 / 25.33 | 13.24 | 4.81 | True | False | LIMITATIONS_REMAIN |
| arc_p090_N | 24.10 / 49.49 | 13.54 / 39.13 | 7.28 | 0.21 | True | True | PASS_FIXED_BASELINE_CASE |
| eight_p030_N | 44.18 / 291.47 | 32.21 / 231.45 | 0.35 | 3.12 | True | False | LIMITATIONS_REMAIN |
| eight_p090_N | 63.08 / 297.67 | 32.76 / 228.55 | 7.07 | 2.85 | True | True | LIMITATIONS_REMAIN |

Every case and all failed checks remain in report.json. Clipping durations, acceleration, angular motion and recovery-band excursions are retained per case. Global distance at the eight crossing can hide wrong progress; independent timed error is screened too. Goal-hold entry times are measured from the planned hold, not a known physical disturbance onset.

Completion is separate from acceptance. A failure of the screen does not imply a fall or loss of all tracking; a position/balance stop with continuing spin is reported separately. No trial tuning, phase exclusion or threshold relaxation is allowed.
