# DH-preview arms: seed-ensemble comparison

46 distinct jobs at start phase +0.30 rad (flat_circle counted once); original gates. Paired RMS uses jobs that both arms completed.

| arm | completed | physical stops | passed | moving RMS median mm | paired RMS vs hardware: lower/higher (p) | paired RMS vs hardware_guided_velocity: lower/higher (p) | paired RMS vs guided_velocity_nryd: lower/higher (p) | paired RMS vs guided_capture_nryd: lower/higher (p) | paired RMS vs guided_capture_soft_nryd: lower/higher (p) |
|---|---:|---:|---:|---:|---|---|---|---|---|
| hardware | 46/46 | 0 | 35/46 | 20.3 | n/a | 2/44 (3.1e-11) | 2/44 (3.1e-11) | 0/46 (2.8e-14) | 2/44 (3.1e-11) |
| hardware_guided_velocity | 46/46 | 0 | 40/46 | 7.8 | 44/2 (3.1e-11) | n/a | 19/19 (1) | 18/28 (0.18) | 24/22 (0.88) |
| guided_velocity_nryd | 46/46 | 0 | 43/46 | 8.0 | 44/2 (3.1e-11) | 19/19 (1) | n/a | 14/32 (0.011) | 21/25 (0.66) |
| guided_capture_nryd | 46/46 | 0 | 15/46 | 7.2 | 46/0 (2.8e-14) | 28/18 (0.18) | 32/14 (0.011) | n/a | 38/8 (9.2e-06) |
| guided_capture_soft_nryd | 46/46 | 0 | 42/46 | 8.1 | 44/2 (3.1e-11) | 22/24 (0.88) | 25/21 (0.66) | 8/38 (9.2e-06) | n/a |

## Per case

| case | hardware | hardware_guided_velocity | guided_velocity_nryd | guided_capture_nryd | guided_capture_soft_nryd |
|---|---|---|---|---|---|
| bank_circle | pass 3/5, stop 0, RMS 24 mm | pass 2/5, stop 0, RMS 9 mm | pass 4/5, stop 0, RMS 9 mm | pass 0/5, stop 0, RMS 7 mm | pass 3/5, stop 0, RMS 8 mm |
| bumps_square | pass 5/5, stop 0, RMS 20 mm | pass 4/5, stop 0, RMS 10 mm | pass 5/5, stop 0, RMS 9 mm | pass 4/5, stop 0, RMS 8 mm | pass 5/5, stop 0, RMS 9 mm |
| flat_circle | pass 1/1, stop 0, RMS 17 mm | pass 0/1, stop 0, RMS 7 mm | pass 1/1, stop 0, RMS 7 mm | pass 0/1, stop 0, RMS 6 mm | pass 1/1, stop 0, RMS 7 mm |
| hills_circle_ccw | pass 4/5, stop 0, RMS 18 mm | pass 4/5, stop 0, RMS 7 mm | pass 5/5, stop 0, RMS 7 mm | pass 4/5, stop 0, RMS 6 mm | pass 5/5, stop 0, RMS 7 mm |
| hills_circle_cw | pass 4/5, stop 0, RMS 19 mm | pass 5/5, stop 0, RMS 6 mm | pass 4/5, stop 0, RMS 6 mm | pass 3/5, stop 0, RMS 7 mm | pass 5/5, stop 0, RMS 7 mm |
| hills_eight_directions | pass 2/5, stop 0, RMS 53 mm | pass 5/5, stop 0, RMS 23 mm | pass 5/5, stop 0, RMS 23 mm | pass 0/5, stop 0, RMS 15 mm | pass 3/5, stop 0, RMS 19 mm |
| pushed_circle | pass 3/5, stop 0, RMS 18 mm | pass 5/5, stop 0, RMS 7 mm | pass 5/5, stop 0, RMS 7 mm | pass 1/5, stop 0, RMS 7 mm | pass 5/5, stop 0, RMS 7 mm |
| rough_figure8 | pass 5/5, stop 0, RMS 21 mm | pass 5/5, stop 0, RMS 9 mm | pass 5/5, stop 0, RMS 9 mm | pass 2/5, stop 0, RMS 7 mm | pass 5/5, stop 0, RMS 8 mm |
| rough_side_to_side | pass 4/5, stop 0, RMS 31 mm | pass 5/5, stop 0, RMS 10 mm | pass 4/5, stop 0, RMS 13 mm | pass 0/5, stop 0, RMS 11 mm | pass 5/5, stop 0, RMS 12 mm |
| slick_figure8 | pass 4/5, stop 0, RMS 20 mm | pass 5/5, stop 0, RMS 7 mm | pass 5/5, stop 0, RMS 7 mm | pass 1/5, stop 0, RMS 7 mm | pass 5/5, stop 0, RMS 8 mm |

## Every run (moving RMS mm; P pass, F failing gates, STOP physical stop)

| case | seed | phase | hardware | hardware_guided_velocity | guided_velocity_nryd | guided_capture_nryd | guided_capture_soft_nryd |
|---|---:|---:|---|---|---|---|---|
| bank_circle | 1 | +0.30 | 24.1 F: settled | 35.0 F: settled | 35.0 P | 7.4 F: saturation,settled | 26.6 F: attitude |
| bank_circle | 2 | +0.30 | 35.7 P | 9.5 P | 9.5 P | 6.8 F: saturation,settled | 7.3 P |
| bank_circle | 3 | +0.30 | 16.5 P | 6.2 F: settled | 9.1 P | 6.9 F: saturation | 8.4 P |
| bank_circle | 4 | +0.30 | 19.0 F: settled | 5.5 P | 5.5 P | 6.5 F: saturation | 5.5 P |
| bank_circle | 7 | +0.30 | 41.1 P | 49.4 F: p95,max,attitude | 49.3 F: p95,max,attitude | 8.8 F: saturation | 58.7 F: rms,p95,max,attitude |
| bumps_square | 1 | +0.30 | 20.2 P | 12.1 P | 8.4 P | 7.7 P | 8.1 P |
| bumps_square | 2 | +0.30 | 27.7 P | 6.9 P | 9.2 P | 7.2 P | 8.6 P |
| bumps_square | 3 | +0.30 | 20.4 P | 10.1 P | 7.2 P | 7.4 P | 8.7 P |
| bumps_square | 4 | +0.30 | 20.5 P | 10.5 F: settled | 15.6 P | 8.1 F: saturation,settled | 8.9 P |
| bumps_square | 7 | +0.30 | 18.9 P | 7.1 P | 10.5 P | 8.5 P | 8.3 P |
| flat_circle | 7 | +0.30 | 16.8 P | 7.0 F: settled | 7.1 P | 6.0 F: settled | 6.6 P |
| hills_circle_ccw | 1 | +0.30 | 16.6 P | 6.7 P | 6.7 P | 6.6 P | 6.7 P |
| hills_circle_ccw | 2 | +0.30 | 17.8 F: settled | 6.7 P | 6.7 P | 7.0 F: settled | 6.7 P |
| hills_circle_ccw | 3 | +0.30 | 18.3 P | 6.1 P | 6.1 P | 5.9 P | 7.1 P |
| hills_circle_ccw | 4 | +0.30 | 16.1 P | 5.8 P | 5.8 P | 5.9 P | 6.5 P |
| hills_circle_ccw | 7 | +0.30 | 21.1 P | 8.0 F: settled | 8.0 P | 6.4 P | 8.1 P |
| hills_circle_cw | 1 | +0.30 | 22.3 P | 6.0 P | 6.0 P | 6.4 P | 7.3 P |
| hills_circle_cw | 2 | +0.30 | 18.7 F: settled | 6.2 P | 6.2 P | 6.8 F: settled | 6.7 P |
| hills_circle_cw | 3 | +0.30 | 18.8 P | 13.6 P | 13.6 F: settled | 7.0 F: saturation | 7.4 P |
| hills_circle_cw | 4 | +0.30 | 18.2 P | 6.1 P | 6.1 P | 6.2 P | 6.6 P |
| hills_circle_cw | 7 | +0.30 | 16.6 P | 7.4 P | 7.4 P | 6.5 P | 7.1 P |
| hills_eight_directions | 1 | +0.30 | 45.6 P | 25.6 P | 25.6 P | 15.3 F: saturation | 18.5 P |
| hills_eight_directions | 2 | +0.30 | 56.0 F: rms,p95,max | 23.1 P | 23.1 P | 15.5 F: saturation | 18.6 P |
| hills_eight_directions | 3 | +0.30 | 45.0 P | 18.3 P | 18.3 P | 15.9 F: saturation | 18.2 P |
| hills_eight_directions | 4 | +0.30 | 53.2 F: rms,p95,settled | 23.0 P | 23.0 P | 15.3 F: saturation | 19.7 F: settled |
| hills_eight_directions | 7 | +0.30 | 55.7 F: rms,p95 | 19.6 P | 19.6 P | 15.5 F: saturation,settled | 17.1 F: settled |
| pushed_circle | 1 | +0.30 | 18.4 P | 7.6 P | 7.7 P | 6.9 F: saturation | 6.5 P |
| pushed_circle | 2 | +0.30 | 16.9 P | 6.7 P | 6.7 P | 6.6 F: attitude,settled | 6.2 P |
| pushed_circle | 3 | +0.30 | 20.5 P | 6.1 P | 6.1 P | 6.0 F: attitude,saturation | 7.2 P |
| pushed_circle | 4 | +0.30 | 17.7 F: settled | 5.3 P | 5.3 P | 6.0 P | 6.3 P |
| pushed_circle | 7 | +0.30 | 20.0 F: settled | 7.9 P | 7.9 P | 6.6 F: attitude | 8.0 P |
| rough_figure8 | 1 | +0.30 | 19.8 P | 6.6 P | 6.6 P | 7.2 P | 7.7 P |
| rough_figure8 | 2 | +0.30 | 21.6 P | 8.6 P | 8.6 P | 7.6 F: saturation | 8.4 P |
| rough_figure8 | 3 | +0.30 | 21.4 P | 10.0 P | 10.0 P | 8.3 F: saturation,settled | 8.8 P |
| rough_figure8 | 4 | +0.30 | 18.5 P | 8.0 P | 8.0 P | 7.1 F: settled | 8.1 P |
| rough_figure8 | 7 | +0.30 | 22.9 P | 20.0 P | 20.0 P | 7.2 P | 10.8 P |
| rough_side_to_side | 1 | +0.30 | 33.6 F: settled | 10.0 P | 9.4 P | 11.0 F: saturation | 14.5 P |
| rough_side_to_side | 2 | +0.30 | 29.6 P | 8.7 P | 25.7 P | 10.9 F: saturation | 11.6 P |
| rough_side_to_side | 3 | +0.30 | 30.3 P | 27.8 P | 13.4 P | 11.8 F: saturation | 12.7 P |
| rough_side_to_side | 4 | +0.30 | 30.6 P | 9.5 P | 27.3 F: settled | 9.7 F: saturation,settled | 11.7 P |
| rough_side_to_side | 7 | +0.30 | 32.1 P | 12.1 P | 12.7 P | 10.3 F: saturation | 11.4 P |
| slick_figure8 | 1 | +0.30 | 27.8 P | 6.6 P | 6.6 P | 7.5 F: settled | 7.5 P |
| slick_figure8 | 2 | +0.30 | 20.1 P | 6.4 P | 6.4 P | 8.3 F: settled | 8.1 P |
| slick_figure8 | 3 | +0.30 | 19.7 P | 7.1 P | 7.1 P | 7.3 P | 8.5 P |
| slick_figure8 | 4 | +0.30 | 16.7 P | 7.7 P | 7.7 P | 6.6 F: settled | 6.8 P |
| slick_figure8 | 7 | +0.30 | 19.4 F: settled | 6.3 P | 6.3 P | 7.6 F: settled | 7.7 P |
| rough_figure8 | 7 | -1.00 | 21.9 P | 7.6 P | 7.6 P | 7.6 F: saturation | 8.1 P |
| rough_figure8 | 7 | +0.90 | 21.4 P | 6.6 P | 6.6 P | 7.8 F: saturation | 7.6 P |

## End of run: last 1 s against the settle limits (completed runs, all phases)

| arm | completed | tilt/speed/attitude outside limits | yaw rate only | worst attitude deg | worst speed m/s |
|---|---:|---:|---:|---:|---:|
| hardware | 48 | 0 | 9 | 0.54 | 0.015 |
| hardware_guided_velocity | 48 | 0 | 5 | 0.38 | 0.026 |
| guided_velocity_nryd | 48 | 0 | 2 | 0.38 | 0.027 |
| guided_capture_nryd | 48 | 4 | 11 | 0.13 | 0.029 |
| guided_capture_soft_nryd | 48 | 0 | 2 | 0.55 | 0.018 |

guided_capture_nryd outside limits: bumps_square_s4_p+0.30, hills_circle_cw_s2_p+0.30, pushed_circle_s2_p+0.30, slick_figure8_s1_p+0.30

## Normal used by the controller vs true ground normal (evaluation only)

| arm | median of run medians deg | worst run p95 deg | worst sample deg |
|---|---:|---:|---:|
| hardware | 0.018 | 4.728 | 5.12 |
| hardware_guided_velocity | 0.015 | 2.957 | 4.67 |
| guided_velocity_nryd | 0.016 | 3.057 | 4.67 |
| guided_capture_nryd | 0.045 | 1.731 | 4.09 |
| guided_capture_soft_nryd | 0.015 | 3.860 | 4.54 |

Sign tests are small-sample screens. The normal error of the native arm is its own estimate.
