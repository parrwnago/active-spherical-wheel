# DH-preview arms: seed-ensemble comparison

46 distinct jobs at start phase +0.30 rad (flat_circle counted once); original gates. Paired RMS uses jobs that both arms completed.

| arm | completed | physical stops | passed | moving RMS median mm | paired RMS vs hardware: lower/higher (p) | paired RMS vs dh_preview: lower/higher (p) | paired RMS vs hardware_guided_velocity: lower/higher (p) | paired RMS vs hardware_guided_capture: lower/higher (p) |
|---|---:|---:|---:|---:|---|---|---|---|
| hardware | 46/46 | 0 | 35/46 | 20.3 | n/a | 11/33 (0.0013) | 2/44 (3.1e-11) | 0/46 (2.8e-14) |
| dh_preview | 44/46 | 2 | 36/46 | 17.5 | 33/11 (0.0013) | n/a | 7/37 (5.3e-06) | 1/43 (5.1e-12) |
| hardware_guided_velocity | 46/46 | 0 | 40/46 | 7.8 | 44/2 (3.1e-11) | 37/7 (5.3e-06) | n/a | 16/30 (0.054) |
| hardware_guided_capture | 46/46 | 0 | 4/46 | 7.4 | 46/0 (2.8e-14) | 43/1 (5.1e-12) | 30/16 (0.054) | n/a |

## Per case

| case | hardware | dh_preview | hardware_guided_velocity | hardware_guided_capture |
|---|---|---|---|---|
| bank_circle | pass 3/5, stop 0, RMS 24 mm | pass 2/5, stop 1, RMS 44 mm | pass 2/5, stop 0, RMS 9 mm | pass 0/5, stop 0, RMS 7 mm |
| bumps_square | pass 5/5, stop 0, RMS 20 mm | pass 4/5, stop 0, RMS 13 mm | pass 4/5, stop 0, RMS 10 mm | pass 1/5, stop 0, RMS 8 mm |
| flat_circle | pass 1/1, stop 0, RMS 17 mm | pass 0/1, stop 0, RMS 9 mm | pass 0/1, stop 0, RMS 7 mm | pass 0/1, stop 0, RMS 6 mm |
| hills_circle_ccw | pass 4/5, stop 0, RMS 18 mm | pass 3/5, stop 0, RMS 15 mm | pass 4/5, stop 0, RMS 7 mm | pass 3/5, stop 0, RMS 6 mm |
| hills_circle_cw | pass 4/5, stop 0, RMS 19 mm | pass 5/5, stop 0, RMS 17 mm | pass 5/5, stop 0, RMS 6 mm | pass 0/5, stop 0, RMS 7 mm |
| hills_eight_directions | pass 2/5, stop 0, RMS 53 mm | pass 4/5, stop 0, RMS 23 mm | pass 5/5, stop 0, RMS 23 mm | pass 0/5, stop 0, RMS 15 mm |
| pushed_circle | pass 3/5, stop 0, RMS 18 mm | pass 5/5, stop 0, RMS 13 mm | pass 5/5, stop 0, RMS 7 mm | pass 0/5, stop 0, RMS 7 mm |
| rough_figure8 | pass 5/5, stop 0, RMS 21 mm | pass 4/5, stop 0, RMS 18 mm | pass 5/5, stop 0, RMS 9 mm | pass 0/5, stop 0, RMS 7 mm |
| rough_side_to_side | pass 4/5, stop 0, RMS 31 mm | pass 5/5, stop 0, RMS 11 mm | pass 5/5, stop 0, RMS 10 mm | pass 0/5, stop 0, RMS 10 mm |
| slick_figure8 | pass 4/5, stop 0, RMS 20 mm | pass 4/5, stop 1, RMS 15 mm | pass 5/5, stop 0, RMS 7 mm | pass 0/5, stop 0, RMS 7 mm |

## Every run (moving RMS mm; P pass, F failing gates, STOP physical stop)

| case | seed | phase | hardware | dh_preview | hardware_guided_velocity | hardware_guided_capture |
|---|---:|---:|---|---|---|---|
| bank_circle | 1 | +0.30 | 24.1 F: settled | 47.6 F: final,closure,settled | 35.0 F: settled | 7.5 F: saturation |
| bank_circle | 2 | +0.30 | 35.7 P | STOP | 9.5 P | 8.6 F: saturation,settled |
| bank_circle | 3 | +0.30 | 16.5 P | 43.2 P | 6.2 F: settled | 6.1 F: saturation |
| bank_circle | 4 | +0.30 | 19.0 F: settled | 44.7 F: p95 | 5.5 P | 6.2 F: saturation,settled |
| bank_circle | 7 | +0.30 | 41.1 P | 36.4 P | 49.4 F: p95,max,attitude | 8.0 F: saturation |
| bumps_square | 1 | +0.30 | 20.2 P | 12.6 P | 12.1 P | 7.4 F: saturation,settled |
| bumps_square | 2 | +0.30 | 27.7 P | 17.8 P | 6.9 P | 7.7 P |
| bumps_square | 3 | +0.30 | 20.4 P | 12.9 F: settled | 10.1 P | 8.1 F: settled |
| bumps_square | 4 | +0.30 | 20.5 P | 25.5 P | 10.5 F: settled | 7.8 F: settled |
| bumps_square | 7 | +0.30 | 18.9 P | 10.6 P | 7.1 P | 7.6 F: settled |
| flat_circle | 7 | +0.30 | 16.8 P | 8.8 F: final,closure,settled | 7.0 F: settled | 6.1 F: settled |
| hills_circle_ccw | 1 | +0.30 | 16.6 P | 7.6 P | 6.7 P | 6.7 P |
| hills_circle_ccw | 2 | +0.30 | 17.8 F: settled | 14.5 P | 6.7 P | 7.0 F: settled |
| hills_circle_ccw | 3 | +0.30 | 18.3 P | 17.6 F: settled | 6.1 P | 5.9 P |
| hills_circle_ccw | 4 | +0.30 | 16.1 P | 11.6 F: settled | 5.8 P | 5.9 P |
| hills_circle_ccw | 7 | +0.30 | 21.1 P | 16.8 P | 8.0 F: settled | 6.4 F: settled |
| hills_circle_cw | 1 | +0.30 | 22.3 P | 8.8 P | 6.0 P | 6.4 F: settled |
| hills_circle_cw | 2 | +0.30 | 18.7 F: settled | 17.3 P | 6.2 P | 6.7 F: settled |
| hills_circle_cw | 3 | +0.30 | 18.8 P | 20.9 P | 13.6 P | 7.0 F: saturation |
| hills_circle_cw | 4 | +0.30 | 18.2 P | 8.1 P | 6.1 P | 6.3 F: settled |
| hills_circle_cw | 7 | +0.30 | 16.6 P | 21.4 P | 7.4 P | 6.5 F: settled |
| hills_eight_directions | 1 | +0.30 | 45.6 P | 28.4 F: settled | 25.6 P | 15.3 F: saturation |
| hills_eight_directions | 2 | +0.30 | 56.0 F: rms,p95,max | 19.8 P | 23.1 P | 15.5 F: saturation |
| hills_eight_directions | 3 | +0.30 | 45.0 P | 35.9 P | 18.3 P | 15.9 F: saturation,settled |
| hills_eight_directions | 4 | +0.30 | 53.2 F: rms,p95,settled | 23.3 P | 23.0 P | 15.3 F: saturation,settled |
| hills_eight_directions | 7 | +0.30 | 55.7 F: rms,p95 | 23.4 P | 19.6 P | 15.5 F: saturation,settled |
| pushed_circle | 1 | +0.30 | 18.4 P | 11.2 P | 7.6 P | 6.9 F: saturation |
| pushed_circle | 2 | +0.30 | 16.9 P | 12.8 P | 6.7 P | 6.6 F: attitude,settled |
| pushed_circle | 3 | +0.30 | 20.5 P | 23.3 P | 6.1 P | 6.0 F: attitude,saturation,settled |
| pushed_circle | 4 | +0.30 | 17.7 F: settled | 18.3 P | 5.3 P | 6.0 F: settled |
| pushed_circle | 7 | +0.30 | 20.0 F: settled | 8.4 P | 7.9 P | 6.6 F: attitude,settled |
| rough_figure8 | 1 | +0.30 | 19.8 P | 12.8 P | 6.6 P | 7.2 F: settled |
| rough_figure8 | 2 | +0.30 | 21.6 P | 17.4 P | 8.6 P | 7.6 F: saturation |
| rough_figure8 | 3 | +0.30 | 21.4 P | 18.2 P | 10.0 P | 8.2 F: saturation,settled |
| rough_figure8 | 4 | +0.30 | 18.5 P | 36.3 F: settled | 8.0 P | 7.1 F: final,closure,settled |
| rough_figure8 | 7 | +0.30 | 22.9 P | 19.6 P | 20.0 P | 7.4 F: settled |
| rough_side_to_side | 1 | +0.30 | 33.6 F: settled | 9.5 P | 10.0 P | 11.9 F: final,closure,saturation,settled |
| rough_side_to_side | 2 | +0.30 | 29.6 P | 13.7 P | 8.7 P | 9.2 F: saturation,settled |
| rough_side_to_side | 3 | +0.30 | 30.3 P | 25.1 P | 27.8 P | 11.5 F: saturation,settled |
| rough_side_to_side | 4 | +0.30 | 30.6 P | 8.9 P | 9.5 P | 8.8 F: settled |
| rough_side_to_side | 7 | +0.30 | 32.1 P | 11.2 P | 12.1 P | 9.8 F: saturation,settled |
| slick_figure8 | 1 | +0.30 | 27.8 P | 9.3 P | 6.6 P | 7.4 F: settled |
| slick_figure8 | 2 | +0.30 | 20.1 P | STOP | 6.4 P | 8.4 F: closure,settled |
| slick_figure8 | 3 | +0.30 | 19.7 P | 9.5 P | 7.1 P | 7.3 F: settled |
| slick_figure8 | 4 | +0.30 | 16.7 P | 26.5 P | 7.7 P | 6.6 F: settled |
| slick_figure8 | 7 | +0.30 | 19.4 F: settled | 20.6 P | 6.3 P | 7.6 F: settled |
| rough_figure8 | 7 | -1.00 | 21.9 P | 29.5 F: settled | 7.6 P | 7.6 F: saturation |
| rough_figure8 | 7 | +0.90 | 21.4 P | 49.7 F: p95 | 6.6 P | 7.8 F: saturation,settled |

## End of run: last 1 s against the settle limits (completed runs, all phases)

| arm | completed | tilt/speed/attitude outside limits | yaw rate only | worst attitude deg | worst speed m/s |
|---|---:|---:|---:|---:|---:|
| hardware | 48 | 0 | 9 | 0.54 | 0.015 |
| dh_preview | 46 | 7 | 1 | 4.64 | 0.330 |
| hardware_guided_velocity | 48 | 0 | 5 | 0.38 | 0.026 |
| hardware_guided_capture | 48 | 2 | 33 | 0.59 | 0.049 |

dh_preview outside limits: bumps_square_s3_p+0.30, flat_circle_s7_p+0.30, hills_circle_ccw_s3_p+0.30, hills_circle_ccw_s4_p+0.30, hills_eight_directions_s1_p+0.30, rough_figure8_s4_p+0.30, rough_figure8_s7_p-1.00

hardware_guided_capture outside limits: rough_figure8_s4_p+0.30, rough_side_to_side_s1_p+0.30

## Normal used by the controller vs true ground normal (evaluation only)

| arm | median of run medians deg | worst run p95 deg | worst sample deg |
|---|---:|---:|---:|
| hardware | 0.018 | 4.728 | 5.12 |
| dh_preview | 0.000 | 0.000 | 0.00 |
| hardware_guided_velocity | 0.015 | 2.957 | 4.67 |
| hardware_guided_capture | 0.044 | 2.836 | 4.09 |

Sign tests are small-sample screens. The normal error of the native arm is its own estimate.
