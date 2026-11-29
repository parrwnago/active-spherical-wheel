# DH-preview arms: seed-ensemble comparison

46 distinct jobs at start phase +0.30 rad (flat_circle counted once); original gates. Paired RMS uses jobs that both arms completed.

| arm | completed | physical stops | passed | moving RMS median mm | paired RMS vs hardware: lower/higher (p) | paired RMS vs hardware_rest_damping: lower/higher (p) |
|---|---:|---:|---:|---:|---|---|
| hardware | 46/46 | 0 | 35/46 | 20.3 | n/a | 21/24 (0.77) |
| hardware_rest_damping | 46/46 | 0 | 44/46 | 20.2 | 24/21 (0.77) | n/a |

## Per case

| case | hardware | hardware_rest_damping |
|---|---|---|
| bank_circle | pass 3/5, stop 0, RMS 24 mm | pass 5/5, stop 0, RMS 24 mm |
| bumps_square | pass 5/5, stop 0, RMS 20 mm | pass 5/5, stop 0, RMS 20 mm |
| flat_circle | pass 1/1, stop 0, RMS 17 mm | pass 1/1, stop 0, RMS 17 mm |
| hills_circle_ccw | pass 4/5, stop 0, RMS 18 mm | pass 5/5, stop 0, RMS 18 mm |
| hills_circle_cw | pass 4/5, stop 0, RMS 19 mm | pass 5/5, stop 0, RMS 19 mm |
| hills_eight_directions | pass 2/5, stop 0, RMS 53 mm | pass 4/5, stop 0, RMS 46 mm |
| pushed_circle | pass 3/5, stop 0, RMS 18 mm | pass 4/5, stop 0, RMS 18 mm |
| rough_figure8 | pass 5/5, stop 0, RMS 21 mm | pass 5/5, stop 0, RMS 21 mm |
| rough_side_to_side | pass 4/5, stop 0, RMS 31 mm | pass 5/5, stop 0, RMS 30 mm |
| slick_figure8 | pass 4/5, stop 0, RMS 20 mm | pass 5/5, stop 0, RMS 20 mm |

## Every run (moving RMS mm; P pass, F failing gates, STOP physical stop)

| case | seed | phase | hardware | hardware_rest_damping |
|---|---:|---:|---|---|
| bank_circle | 1 | +0.30 | 24.1 F: settled | 24.0 P |
| bank_circle | 2 | +0.30 | 35.7 P | 35.7 P |
| bank_circle | 3 | +0.30 | 16.5 P | 16.5 P |
| bank_circle | 4 | +0.30 | 19.0 F: settled | 19.0 P |
| bank_circle | 7 | +0.30 | 41.1 P | 41.1 P |
| bumps_square | 1 | +0.30 | 20.2 P | 20.8 P |
| bumps_square | 2 | +0.30 | 27.7 P | 18.5 P |
| bumps_square | 3 | +0.30 | 20.4 P | 19.9 P |
| bumps_square | 4 | +0.30 | 20.5 P | 26.1 P |
| bumps_square | 7 | +0.30 | 18.9 P | 20.2 P |
| flat_circle | 7 | +0.30 | 16.8 P | 16.7 P |
| hills_circle_ccw | 1 | +0.30 | 16.6 P | 16.5 P |
| hills_circle_ccw | 2 | +0.30 | 17.8 F: settled | 17.8 P |
| hills_circle_ccw | 3 | +0.30 | 18.3 P | 18.3 P |
| hills_circle_ccw | 4 | +0.30 | 16.1 P | 16.1 P |
| hills_circle_ccw | 7 | +0.30 | 21.1 P | 20.5 P |
| hills_circle_cw | 1 | +0.30 | 22.3 P | 22.3 P |
| hills_circle_cw | 2 | +0.30 | 18.7 F: settled | 18.7 P |
| hills_circle_cw | 3 | +0.30 | 18.8 P | 18.8 P |
| hills_circle_cw | 4 | +0.30 | 18.2 P | 18.1 P |
| hills_circle_cw | 7 | +0.30 | 16.6 P | 16.6 P |
| hills_eight_directions | 1 | +0.30 | 45.6 P | 45.1 P |
| hills_eight_directions | 2 | +0.30 | 56.0 F: rms,p95,max | 46.3 P |
| hills_eight_directions | 3 | +0.30 | 45.0 P | 46.9 P |
| hills_eight_directions | 4 | +0.30 | 53.2 F: rms,p95,settled | 45.8 P |
| hills_eight_directions | 7 | +0.30 | 55.7 F: rms,p95 | 47.2 F: settled |
| pushed_circle | 1 | +0.30 | 18.4 P | 18.3 P |
| pushed_circle | 2 | +0.30 | 16.9 P | 16.9 P |
| pushed_circle | 3 | +0.30 | 20.5 P | 20.5 P |
| pushed_circle | 4 | +0.30 | 17.7 F: settled | 17.7 F: settled |
| pushed_circle | 7 | +0.30 | 20.0 F: settled | 19.9 P |
| rough_figure8 | 1 | +0.30 | 19.8 P | 19.8 P |
| rough_figure8 | 2 | +0.30 | 21.6 P | 21.6 P |
| rough_figure8 | 3 | +0.30 | 21.4 P | 21.4 P |
| rough_figure8 | 4 | +0.30 | 18.5 P | 18.5 P |
| rough_figure8 | 7 | +0.30 | 22.9 P | 22.9 P |
| rough_side_to_side | 1 | +0.30 | 33.6 F: settled | 28.3 P |
| rough_side_to_side | 2 | +0.30 | 29.6 P | 29.7 P |
| rough_side_to_side | 3 | +0.30 | 30.3 P | 39.2 P |
| rough_side_to_side | 4 | +0.30 | 30.6 P | 30.7 P |
| rough_side_to_side | 7 | +0.30 | 32.1 P | 29.2 P |
| slick_figure8 | 1 | +0.30 | 27.8 P | 28.0 P |
| slick_figure8 | 2 | +0.30 | 20.1 P | 20.2 P |
| slick_figure8 | 3 | +0.30 | 19.7 P | 19.7 P |
| slick_figure8 | 4 | +0.30 | 16.7 P | 16.8 P |
| slick_figure8 | 7 | +0.30 | 19.4 F: settled | 19.6 P |
| rough_figure8 | 7 | -1.00 | 21.9 P | 21.9 P |
| rough_figure8 | 7 | +0.90 | 21.4 P | 21.3 P |

## End of run: last 1 s against the settle limits (completed runs, all phases)

| arm | completed | tilt/speed/attitude outside limits | yaw rate only | worst attitude deg | worst speed m/s |
|---|---:|---:|---:|---:|---:|
| hardware | 48 | 0 | 9 | 0.54 | 0.015 |
| hardware_rest_damping | 48 | 0 | 2 | 0.54 | 0.015 |

## Normal used by the controller vs true ground normal (evaluation only)

| arm | median of run medians deg | worst run p95 deg | worst sample deg |
|---|---:|---:|---:|
| hardware | 0.018 | 4.728 | 5.12 |
| hardware_rest_damping | 0.017 | 4.780 | 5.13 |

Sign tests are small-sample screens. The normal error of the native arm is its own estimate.
