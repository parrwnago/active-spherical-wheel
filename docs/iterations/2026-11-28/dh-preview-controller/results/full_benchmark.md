# Full MuJoCo mobility benchmark: 10 cases x 5 terrain seeds

Upstream runtime 5d96001 (src/config identical to main ae8293a). Original mobility gates, input bounds
and start states. Exact simulated state for every arm; the two DH-preview arms also use the known terrain
map. flat_circle terrain does not depend on the seed, so it counts once: 46 distinct jobs at +0.30 rad.

| configuration | completed | physical stops | passed (original gates) | moving RMS median mm | paired RMS vs hardware: lower/higher (sign-test p) |
|---|---:|---:|---:|---:|---|
| GitHub hardware (default) | 46/46 | 0 | 35/46 | 20.3 | n/a |
| Original combined DH preview | 40/46 | 6 | 26/46 | 27.6 | 11/29 (0.006) |
| DHP-01: v2 + traction + graze avoidance | 44/46 | 2 | 36/46 | 17.5 | 33/11 (0.001) |

## Per case (5 seeds; flat_circle 1)

| case | GitHub hardware (default) | Original combined DH preview | DHP-01: v2 + traction + graze avoidance |
|---|---|---|---|
| flat_circle | pass 1/1, stop 0, RMS 17 mm | pass 1/1, stop 0, RMS 31 mm | pass 0/1, stop 0, RMS 9 mm |
| hills_circle_ccw | pass 4/5, stop 0, RMS 18 mm | pass 4/5, stop 0, RMS 19 mm | pass 3/5, stop 0, RMS 15 mm |
| hills_circle_cw | pass 4/5, stop 0, RMS 19 mm | pass 2/5, stop 0, RMS 33 mm | pass 5/5, stop 0, RMS 17 mm |
| rough_figure8 | pass 5/5, stop 0, RMS 21 mm | pass 3/5, stop 0, RMS 27 mm | pass 4/5, stop 0, RMS 18 mm |
| rough_side_to_side | pass 4/5, stop 0, RMS 31 mm | pass 2/5, stop 0, RMS 40 mm | pass 5/5, stop 0, RMS 11 mm |
| bank_circle | pass 3/5, stop 0, RMS 24 mm | pass 3/5, stop 2, RMS 26 mm | pass 2/5, stop 1, RMS 44 mm |
| bumps_square | pass 5/5, stop 0, RMS 20 mm | pass 2/5, stop 0, RMS 27 mm | pass 4/5, stop 0, RMS 13 mm |
| slick_figure8 | pass 4/5, stop 0, RMS 20 mm | pass 1/5, stop 3, RMS 34 mm | pass 4/5, stop 1, RMS 15 mm |
| hills_eight_directions | pass 2/5, stop 0, RMS 53 mm | pass 3/5, stop 1, RMS 37 mm | pass 4/5, stop 0, RMS 23 mm |
| pushed_circle | pass 3/5, stop 0, RMS 18 mm | pass 5/5, stop 0, RMS 20 mm | pass 5/5, stop 0, RMS 13 mm |

## Every run (moving RMS mm; P pass, p* fails only by residual yaw rate in `settled`, F fail, STOP physical stop)

| case | seed | phase | GitHub hardware (default) | Original combined DH preview | DHP-01: v2 + traction + graze avoidance |
|---|---:|---:|---|---|---|
| flat_circle | 7 | +0.30 | 16.8 P | 31.2 P | 8.8 F |
| hills_circle_ccw | 7 | +0.30 | 21.1 P | 17.1 P | 16.8 P |
| hills_circle_ccw | 1 | +0.30 | 16.6 P | 29.7 P | 7.6 P |
| hills_circle_ccw | 2 | +0.30 | 17.8 p* | 28.5 P | 14.5 P |
| hills_circle_ccw | 3 | +0.30 | 18.3 P | 19.2 F | 17.6 F |
| hills_circle_ccw | 4 | +0.30 | 16.1 P | 19.0 P | 11.6 F |
| hills_circle_cw | 7 | +0.30 | 16.6 P | 35.3 p* | 21.4 P |
| hills_circle_cw | 1 | +0.30 | 22.3 P | 18.9 P | 8.8 P |
| hills_circle_cw | 2 | +0.30 | 18.7 p* | 33.4 P | 17.3 P |
| hills_circle_cw | 3 | +0.30 | 18.8 P | 33.4 p* | 20.9 P |
| hills_circle_cw | 4 | +0.30 | 18.2 P | 37.6 p* | 8.1 P |
| rough_figure8 | 7 | +0.30 | 22.9 P | 32.0 P | 19.6 P |
| rough_figure8 | 1 | +0.30 | 19.8 P | 25.9 P | 12.8 P |
| rough_figure8 | 2 | +0.30 | 21.6 P | 26.6 F | 17.4 P |
| rough_figure8 | 3 | +0.30 | 21.4 P | 33.3 F | 18.2 P |
| rough_figure8 | 4 | +0.30 | 18.5 P | 24.5 P | 36.3 F |
| rough_side_to_side | 7 | +0.30 | 32.1 P | 58.6 F | 11.2 P |
| rough_side_to_side | 1 | +0.30 | 33.6 p* | 10.5 P | 9.5 P |
| rough_side_to_side | 2 | +0.30 | 29.6 P | 47.4 F | 13.7 P |
| rough_side_to_side | 3 | +0.30 | 30.3 P | 40.4 p* | 25.1 P |
| rough_side_to_side | 4 | +0.30 | 30.6 P | 11.0 P | 8.9 P |
| bank_circle | 7 | +0.30 | 41.1 P | STOP | 36.4 P |
| bank_circle | 1 | +0.30 | 24.1 p* | STOP | 47.6 F |
| bank_circle | 2 | +0.30 | 35.7 P | 22.9 P | STOP |
| bank_circle | 3 | +0.30 | 16.5 P | 26.0 P | 43.2 P |
| bank_circle | 4 | +0.30 | 19.0 p* | 28.9 P | 44.7 F |
| bumps_square | 7 | +0.30 | 18.9 P | 63.9 F | 10.6 P |
| bumps_square | 1 | +0.30 | 20.2 P | 25.5 P | 12.6 P |
| bumps_square | 2 | +0.30 | 27.7 P | 17.3 F | 17.8 P |
| bumps_square | 3 | +0.30 | 20.4 P | 28.1 P | 12.9 F |
| bumps_square | 4 | +0.30 | 20.5 P | 27.1 p* | 25.5 P |
| slick_figure8 | 7 | +0.30 | 19.4 p* | 37.4 p* | 20.6 P |
| slick_figure8 | 1 | +0.30 | 27.8 P | STOP | 9.3 P |
| slick_figure8 | 2 | +0.30 | 20.1 P | STOP | STOP |
| slick_figure8 | 3 | +0.30 | 19.7 P | STOP | 9.5 P |
| slick_figure8 | 4 | +0.30 | 16.7 P | 29.8 P | 26.5 P |
| hills_eight_directions | 7 | +0.30 | 55.7 F | 26.5 P | 23.4 P |
| hills_eight_directions | 1 | +0.30 | 45.6 P | 32.2 P | 28.4 F |
| hills_eight_directions | 2 | +0.30 | 56.0 F | 42.2 P | 19.8 P |
| hills_eight_directions | 3 | +0.30 | 45.0 P | 65.0 F | 35.9 P |
| hills_eight_directions | 4 | +0.30 | 53.2 F | STOP | 23.3 P |
| pushed_circle | 7 | +0.30 | 20.0 p* | 16.3 P | 8.4 P |
| pushed_circle | 1 | +0.30 | 18.4 P | 24.3 P | 11.2 P |
| pushed_circle | 2 | +0.30 | 16.9 P | 22.9 P | 12.8 P |
| pushed_circle | 3 | +0.30 | 20.5 P | 19.7 P | 23.3 P |
| pushed_circle | 4 | +0.30 | 17.7 p* | 20.0 P | 18.3 P |
| rough_figure8 | 7 | -1.00 | 21.9 P | 29.4 P | 29.5 F |
| rough_figure8 | 7 | +0.90 | 21.4 P | 21.7 P | 49.7 F |

Sign tests are small-sample screens. `p*` is a diagnostic (settled gate with |omega_xy| instead of |omega|), not a gate.
