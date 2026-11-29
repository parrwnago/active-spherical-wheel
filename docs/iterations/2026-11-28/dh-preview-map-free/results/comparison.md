# DH-preview arms: seed-ensemble comparison

46 distinct jobs at start phase +0.30 rad (flat_circle counted once); original gates. Paired RMS uses jobs that both arms completed.

| arm | completed | physical stops | passed | moving RMS median mm | paired RMS vs hardware: lower/higher (p) | paired RMS vs dh_preview: lower/higher (p) | paired RMS vs dh_preview_estimate: lower/higher (p) |
|---|---:|---:|---:|---:|---|---|---|
| hardware | 46/46 | 0 | 35/46 | 20.3 | n/a | 11/33 (0.0013) | 18/23 (0.53) |
| dh_preview | 44/46 | 2 | 36/46 | 17.5 | 33/11 (0.0013) | n/a | 27/13 (0.038) |
| dh_preview_estimate | 41/46 | 5 | 32/46 | 22.6 | 23/18 (0.53) | 13/27 (0.038) | n/a |

## Per case

| case | hardware | dh_preview | dh_preview_estimate |
|---|---|---|---|
| bank_circle | pass 3/5, stop 0, RMS 24 mm | pass 2/5, stop 1, RMS 44 mm | pass 3/5, stop 1, RMS 37 mm |
| bumps_square | pass 5/5, stop 0, RMS 20 mm | pass 4/5, stop 0, RMS 13 mm | pass 4/5, stop 0, RMS 15 mm |
| flat_circle | pass 1/1, stop 0, RMS 17 mm | pass 0/1, stop 0, RMS 9 mm | pass 0/1, stop 0, RMS 28 mm |
| hills_circle_ccw | pass 4/5, stop 0, RMS 18 mm | pass 3/5, stop 0, RMS 15 mm | pass 4/5, stop 0, RMS 16 mm |
| hills_circle_cw | pass 4/5, stop 0, RMS 19 mm | pass 5/5, stop 0, RMS 17 mm | pass 5/5, stop 0, RMS 22 mm |
| hills_eight_directions | pass 2/5, stop 0, RMS 53 mm | pass 4/5, stop 0, RMS 23 mm | pass 3/5, stop 0, RMS 29 mm |
| pushed_circle | pass 3/5, stop 0, RMS 18 mm | pass 5/5, stop 0, RMS 13 mm | pass 4/5, stop 0, RMS 18 mm |
| rough_figure8 | pass 5/5, stop 0, RMS 21 mm | pass 4/5, stop 0, RMS 18 mm | pass 4/5, stop 0, RMS 24 mm |
| rough_side_to_side | pass 4/5, stop 0, RMS 31 mm | pass 5/5, stop 0, RMS 11 mm | pass 4/5, stop 0, RMS 10 mm |
| slick_figure8 | pass 4/5, stop 0, RMS 20 mm | pass 4/5, stop 1, RMS 15 mm | pass 1/5, stop 4, RMS 9 mm |

## Every run (moving RMS mm; P pass, F failing gates, STOP physical stop)

| case | seed | phase | hardware | dh_preview | dh_preview_estimate |
|---|---:|---:|---|---|---|
| bank_circle | 1 | +0.30 | 24.1 F: settled | 47.6 F: final,closure,settled | 37.8 P |
| bank_circle | 2 | +0.30 | 35.7 P | STOP | 36.3 P |
| bank_circle | 3 | +0.30 | 16.5 P | 43.2 P | 57.1 F: rms,p95,settled |
| bank_circle | 4 | +0.30 | 19.0 F: settled | 44.7 F: p95 | STOP |
| bank_circle | 7 | +0.30 | 41.1 P | 36.4 P | 29.8 P |
| bumps_square | 1 | +0.30 | 20.2 P | 12.6 P | 12.7 P |
| bumps_square | 2 | +0.30 | 27.7 P | 17.8 P | 15.6 F: settled |
| bumps_square | 3 | +0.30 | 20.4 P | 12.9 F: settled | 15.2 P |
| bumps_square | 4 | +0.30 | 20.5 P | 25.5 P | 18.8 P |
| bumps_square | 7 | +0.30 | 18.9 P | 10.6 P | 9.5 P |
| flat_circle | 7 | +0.30 | 16.8 P | 8.8 F: final,closure,settled | 28.2 F: settled |
| hills_circle_ccw | 1 | +0.30 | 16.6 P | 7.6 P | 11.5 P |
| hills_circle_ccw | 2 | +0.30 | 17.8 F: settled | 14.5 P | 30.5 F: settled |
| hills_circle_ccw | 3 | +0.30 | 18.3 P | 17.6 F: settled | 29.3 P |
| hills_circle_ccw | 4 | +0.30 | 16.1 P | 11.6 F: settled | 16.2 P |
| hills_circle_ccw | 7 | +0.30 | 21.1 P | 16.8 P | 15.3 P |
| hills_circle_cw | 1 | +0.30 | 22.3 P | 8.8 P | 26.8 P |
| hills_circle_cw | 2 | +0.30 | 18.7 F: settled | 17.3 P | 22.4 P |
| hills_circle_cw | 3 | +0.30 | 18.8 P | 20.9 P | 22.6 P |
| hills_circle_cw | 4 | +0.30 | 18.2 P | 8.1 P | 15.9 P |
| hills_circle_cw | 7 | +0.30 | 16.6 P | 21.4 P | 9.1 P |
| hills_eight_directions | 1 | +0.30 | 45.6 P | 28.4 F: settled | 23.2 P |
| hills_eight_directions | 2 | +0.30 | 56.0 F: rms,p95,max | 19.8 P | 29.4 P |
| hills_eight_directions | 3 | +0.30 | 45.0 P | 35.9 P | 46.3 F: p95,settled |
| hills_eight_directions | 4 | +0.30 | 53.2 F: rms,p95,settled | 23.3 P | 30.3 F: final,closure,settled |
| hills_eight_directions | 7 | +0.30 | 55.7 F: rms,p95 | 23.4 P | 28.6 P |
| pushed_circle | 1 | +0.30 | 18.4 P | 11.2 P | 12.4 P |
| pushed_circle | 2 | +0.30 | 16.9 P | 12.8 P | 30.3 P |
| pushed_circle | 3 | +0.30 | 20.5 P | 23.3 P | 28.4 P |
| pushed_circle | 4 | +0.30 | 17.7 F: settled | 18.3 P | 18.1 F: settled |
| pushed_circle | 7 | +0.30 | 20.0 F: settled | 8.4 P | 15.9 P |
| rough_figure8 | 1 | +0.30 | 19.8 P | 12.8 P | 10.5 P |
| rough_figure8 | 2 | +0.30 | 21.6 P | 17.4 P | 21.4 P |
| rough_figure8 | 3 | +0.30 | 21.4 P | 18.2 P | 27.9 P |
| rough_figure8 | 4 | +0.30 | 18.5 P | 36.3 F: settled | 24.0 F: settled |
| rough_figure8 | 7 | +0.30 | 22.9 P | 19.6 P | 27.7 P |
| rough_side_to_side | 1 | +0.30 | 33.6 F: settled | 9.5 P | 10.2 P |
| rough_side_to_side | 2 | +0.30 | 29.6 P | 13.7 P | 22.9 P |
| rough_side_to_side | 3 | +0.30 | 30.3 P | 25.1 P | 57.6 F: rms,p95,settled |
| rough_side_to_side | 4 | +0.30 | 30.6 P | 8.9 P | 9.7 P |
| rough_side_to_side | 7 | +0.30 | 32.1 P | 11.2 P | 7.9 P |
| slick_figure8 | 1 | +0.30 | 27.8 P | 9.3 P | 9.0 P |
| slick_figure8 | 2 | +0.30 | 20.1 P | STOP | STOP |
| slick_figure8 | 3 | +0.30 | 19.7 P | 9.5 P | STOP |
| slick_figure8 | 4 | +0.30 | 16.7 P | 26.5 P | STOP |
| slick_figure8 | 7 | +0.30 | 19.4 F: settled | 20.6 P | STOP |
| rough_figure8 | 7 | -1.00 | 21.9 P | 29.5 F: settled | 26.8 P |
| rough_figure8 | 7 | +0.90 | 21.4 P | 49.7 F: p95 | 30.0 P |

## End of run: last 1 s against the settle limits (completed runs, all phases)

| arm | completed | tilt/speed/attitude outside limits | yaw rate only | worst attitude deg | worst speed m/s |
|---|---:|---:|---:|---:|---:|
| hardware | 48 | 0 | 9 | 0.54 | 0.015 |
| dh_preview | 46 | 7 | 1 | 4.64 | 0.330 |
| dh_preview_estimate | 43 | 6 | 3 | 4.27 | 0.361 |

dh_preview outside limits: bumps_square_s3_p+0.30, flat_circle_s7_p+0.30, hills_circle_ccw_s3_p+0.30, hills_circle_ccw_s4_p+0.30, hills_eight_directions_s1_p+0.30, rough_figure8_s4_p+0.30, rough_figure8_s7_p-1.00

dh_preview_estimate outside limits: bumps_square_s2_p+0.30, flat_circle_s7_p+0.30, hills_eight_directions_s3_p+0.30, hills_eight_directions_s4_p+0.30, pushed_circle_s4_p+0.30, rough_figure8_s4_p+0.30

## Normal used by the controller vs true ground normal (evaluation only)

| arm | median of run medians deg | worst run p95 deg | worst sample deg |
|---|---:|---:|---:|
| hardware | 0.018 | 4.728 | 5.12 |
| dh_preview | 0.000 | 0.000 | 0.00 |
| dh_preview_estimate | 0.015 | 1.085 | 6.25 |

Sign tests are small-sample screens. The normal error of the native arm is its own estimate.
