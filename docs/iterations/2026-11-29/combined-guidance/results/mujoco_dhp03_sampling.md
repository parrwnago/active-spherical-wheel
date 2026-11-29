# DH-preview arms: seed-ensemble comparison

46 distinct jobs at start phase +0.30 rad (flat_circle counted once); original gates. Paired RMS uses jobs that both arms completed.

| arm | completed | physical stops | passed | moving RMS median mm | paired RMS vs hardware: lower/higher (p) | paired RMS vs dh_preview_estimate: lower/higher (p) | paired RMS vs sampling: lower/higher (p) | paired RMS vs sampling_estimate: lower/higher (p) |
|---|---:|---:|---:|---:|---|---|---|---|
| hardware | 46/46 | 0 | 35/46 | 20.3 | n/a | 18/23 (0.53) | 15/27 (0.088) | 11/20 (0.15) |
| dh_preview_estimate | 41/46 | 5 | 32/46 | 22.6 | 23/18 (0.53) | n/a | 20/18 (0.87) | 17/13 (0.58) |
| sampling | 42/46 | 4 | 32/46 | 18.0 | 27/15 (0.088) | 18/20 (0.87) | n/a | 19/11 (0.2) |
| sampling_estimate | 31/46 | 15 | 21/46 | 18.1 | 20/11 (0.15) | 13/17 (0.58) | 11/19 (0.2) | n/a |

## Per case

| case | hardware | dh_preview_estimate | sampling | sampling_estimate |
|---|---|---|---|---|
| bank_circle | pass 3/5, stop 0, RMS 24 mm | pass 3/5, stop 1, RMS 37 mm | pass 0/5, stop 2, RMS 60 mm | pass 1/5, stop 2, RMS 54 mm |
| bumps_square | pass 5/5, stop 0, RMS 20 mm | pass 4/5, stop 0, RMS 15 mm | pass 5/5, stop 0, RMS 19 mm | pass 3/5, stop 0, RMS 22 mm |
| flat_circle | pass 1/1, stop 0, RMS 17 mm | pass 0/1, stop 0, RMS 28 mm | pass 0/1, stop 0, RMS 17 mm | pass 0/1, stop 1, RMS nan mm |
| hills_circle_ccw | pass 4/5, stop 0, RMS 18 mm | pass 4/5, stop 0, RMS 16 mm | pass 5/5, stop 0, RMS 15 mm | pass 3/5, stop 0, RMS 18 mm |
| hills_circle_cw | pass 4/5, stop 0, RMS 19 mm | pass 5/5, stop 0, RMS 22 mm | pass 3/5, stop 0, RMS 21 mm | pass 4/5, stop 1, RMS 15 mm |
| hills_eight_directions | pass 2/5, stop 0, RMS 53 mm | pass 3/5, stop 0, RMS 29 mm | pass 3/5, stop 1, RMS 24 mm | pass 1/5, stop 2, RMS 33 mm |
| pushed_circle | pass 3/5, stop 0, RMS 18 mm | pass 4/5, stop 0, RMS 18 mm | pass 5/5, stop 0, RMS 14 mm | pass 5/5, stop 0, RMS 18 mm |
| rough_figure8 | pass 5/5, stop 0, RMS 21 mm | pass 4/5, stop 0, RMS 24 mm | pass 4/5, stop 0, RMS 18 mm | pass 1/5, stop 2, RMS 15 mm |
| rough_side_to_side | pass 4/5, stop 0, RMS 31 mm | pass 4/5, stop 0, RMS 10 mm | pass 4/5, stop 0, RMS 13 mm | pass 2/5, stop 3, RMS 23 mm |
| slick_figure8 | pass 4/5, stop 0, RMS 20 mm | pass 1/5, stop 4, RMS 9 mm | pass 3/5, stop 1, RMS 18 mm | pass 1/5, stop 4, RMS 21 mm |

## Every run (moving RMS mm; P pass, F failing gates, STOP physical stop)

| case | seed | phase | hardware | dh_preview_estimate | sampling | sampling_estimate |
|---|---:|---:|---|---|---|---|
| bank_circle | 1 | +0.30 | 24.1 F: settled | 37.8 P | STOP | STOP |
| bank_circle | 2 | +0.30 | 35.7 P | 36.3 P | STOP | 32.3 P |
| bank_circle | 3 | +0.30 | 16.5 P | 57.1 F: rms,p95,settled | 30.7 F: attitude | 53.9 F: rms,p95,attitude,settled |
| bank_circle | 4 | +0.30 | 19.0 F: settled | STOP | 59.8 F: rms,p95,attitude | STOP |
| bank_circle | 7 | +0.30 | 41.1 P | 29.8 P | 66.3 F: rms,p95,attitude,settled | 98.2 F: rms,p95,max,final,attitude,settled |
| bumps_square | 1 | +0.30 | 20.2 P | 12.7 P | 15.2 P | 67.5 F: rms,p95,final,closure,attitude,settled |
| bumps_square | 2 | +0.30 | 27.7 P | 15.6 F: settled | 16.9 P | 22.2 P |
| bumps_square | 3 | +0.30 | 20.4 P | 15.2 P | 24.9 P | 37.5 F: settled |
| bumps_square | 4 | +0.30 | 20.5 P | 18.8 P | 21.2 P | 16.9 P |
| bumps_square | 7 | +0.30 | 18.9 P | 9.5 P | 18.6 P | 15.8 P |
| flat_circle | 7 | +0.30 | 16.8 P | 28.2 F: settled | 17.2 F: settled | STOP |
| hills_circle_ccw | 1 | +0.30 | 16.6 P | 11.5 P | 13.4 P | 15.0 P |
| hills_circle_ccw | 2 | +0.30 | 17.8 F: settled | 30.5 F: settled | 18.2 P | 14.4 P |
| hills_circle_ccw | 3 | +0.30 | 18.3 P | 29.3 P | 14.4 P | 36.0 F: closure,settled |
| hills_circle_ccw | 4 | +0.30 | 16.1 P | 16.2 P | 15.5 P | 19.2 F: settled |
| hills_circle_ccw | 7 | +0.30 | 21.1 P | 15.3 P | 15.5 P | 17.6 P |
| hills_circle_cw | 1 | +0.30 | 22.3 P | 26.8 P | 13.3 P | 17.6 P |
| hills_circle_cw | 2 | +0.30 | 18.7 F: settled | 22.4 P | 20.9 F: settled | 12.6 P |
| hills_circle_cw | 3 | +0.30 | 18.8 P | 22.6 P | 58.7 F: rms,p95,final,closure,settled | 15.3 P |
| hills_circle_cw | 4 | +0.30 | 18.2 P | 15.9 P | 21.1 P | 13.8 P |
| hills_circle_cw | 7 | +0.30 | 16.6 P | 9.1 P | 13.9 P | STOP |
| hills_eight_directions | 1 | +0.30 | 45.6 P | 23.2 P | 24.5 P | 21.7 P |
| hills_eight_directions | 2 | +0.30 | 56.0 F: rms,p95,max | 29.4 P | 24.1 P | STOP |
| hills_eight_directions | 3 | +0.30 | 45.0 P | 46.3 F: p95,settled | STOP | STOP |
| hills_eight_directions | 4 | +0.30 | 53.2 F: rms,p95,settled | 30.3 F: final,closure,settled | 19.6 P | 88.0 F: rms,p95,max,final,closure,attitude,settled |
| hills_eight_directions | 7 | +0.30 | 55.7 F: rms,p95 | 28.6 P | 58.2 F: rms,p95,max,final,closure,attitude,settled | 32.8 F: settled |
| pushed_circle | 1 | +0.30 | 18.4 P | 12.4 P | 13.8 P | 18.1 P |
| pushed_circle | 2 | +0.30 | 16.9 P | 30.3 P | 19.0 P | 14.9 P |
| pushed_circle | 3 | +0.30 | 20.5 P | 28.4 P | 13.0 P | 39.8 P |
| pushed_circle | 4 | +0.30 | 17.7 F: settled | 18.1 F: settled | 14.4 P | 18.2 P |
| pushed_circle | 7 | +0.30 | 20.0 F: settled | 15.9 P | 15.0 P | 16.6 P |
| rough_figure8 | 1 | +0.30 | 19.8 P | 10.5 P | 17.9 P | 15.1 P |
| rough_figure8 | 2 | +0.30 | 21.6 P | 21.4 P | 13.6 P | 15.5 F: settled |
| rough_figure8 | 3 | +0.30 | 21.4 P | 27.9 P | 18.3 F: settled | STOP |
| rough_figure8 | 4 | +0.30 | 18.5 P | 24.0 F: settled | 14.1 P | 15.6 F: attitude,settled |
| rough_figure8 | 7 | +0.30 | 22.9 P | 27.7 P | 18.4 P | STOP |
| rough_side_to_side | 1 | +0.30 | 33.6 F: settled | 10.2 P | 10.4 P | STOP |
| rough_side_to_side | 2 | +0.30 | 29.6 P | 22.9 P | 29.6 F: final,closure,settled | STOP |
| rough_side_to_side | 3 | +0.30 | 30.3 P | 57.6 F: rms,p95,settled | 40.8 P | 33.6 P |
| rough_side_to_side | 4 | +0.30 | 30.6 P | 9.7 P | 11.1 P | 11.9 P |
| rough_side_to_side | 7 | +0.30 | 32.1 P | 7.9 P | 13.1 P | STOP |
| slick_figure8 | 1 | +0.30 | 27.8 P | 9.0 P | 16.4 P | STOP |
| slick_figure8 | 2 | +0.30 | 20.1 P | STOP | STOP | STOP |
| slick_figure8 | 3 | +0.30 | 19.7 P | STOP | 26.7 P | STOP |
| slick_figure8 | 4 | +0.30 | 16.7 P | STOP | 14.8 F: settled | 21.2 P |
| slick_figure8 | 7 | +0.30 | 19.4 F: settled | STOP | 18.9 P | STOP |
| rough_figure8 | 7 | -1.00 | 21.9 P | 26.8 P | 31.2 F: settled | 16.1 P |
| rough_figure8 | 7 | +0.90 | 21.4 P | 30.0 P | 23.7 P | 21.3 P |

## End of run: last 1 s against the settle limits (completed runs, all phases)

| arm | completed | tilt/speed/attitude outside limits | yaw rate only | worst attitude deg | worst speed m/s |
|---|---:|---:|---:|---:|---:|
| hardware | 48 | 0 | 9 | 0.54 | 0.015 |
| dh_preview_estimate | 43 | 6 | 3 | 4.27 | 0.361 |
| sampling | 44 | 3 | 6 | 4.29 | 0.343 |
| sampling_estimate | 33 | 6 | 4 | 12.58 | 0.594 |

dh_preview_estimate outside limits: bumps_square_s2_p+0.30, flat_circle_s7_p+0.30, hills_eight_directions_s3_p+0.30, hills_eight_directions_s4_p+0.30, pushed_circle_s4_p+0.30, rough_figure8_s4_p+0.30

sampling outside limits: hills_eight_directions_s7_p+0.30, rough_side_to_side_s2_p+0.30, slick_figure8_s4_p+0.30

sampling_estimate outside limits: bank_circle_s3_p+0.30, bank_circle_s7_p+0.30, hills_circle_ccw_s4_p+0.30, hills_eight_directions_s4_p+0.30, rough_figure8_s2_p+0.30, rough_figure8_s4_p+0.30

## Normal used by the controller vs true ground normal (evaluation only)

| arm | median of run medians deg | worst run p95 deg | worst sample deg |
|---|---:|---:|---:|
| hardware | 0.018 | 4.728 | 5.12 |
| dh_preview_estimate | 0.015 | 1.085 | 6.25 |
| sampling | 0.000 | 0.000 | 0.00 |
| sampling_estimate | 0.015 | 2.092 | 11.05 |

Sign tests are small-sample screens. The normal error of the native arm is its own estimate.
