# Gazebo ERC Mars yard: 11 routes x 4 start phases (0.30, 0.90, 2.20, -1.00), fresh process per job

| arm | completed | passed all gates | moving RMS median mm | lower/higher RMS than N | rms fails | attitude fails | settled fails | saturation fails |
|---|---:|---:|---:|---|---:|---:|---:|---:|
| contact-aware N | 37/44 | 4/44 | 52.3 | 0/0 | 25 | 32 | 32 | 6 |
| N + NRYD | 37/44 | 3/44 | 51.7 | 5/2 | 24 | 32 | 27 | 6 |
| N + G1 + NRYD | 35/44 | 4/44 | 32.1 | 30/3 | 13 | 37 | 28 | 6 |
| N + G2 + NRYD | 35/44 | 0/44 | 29.2 | 30/4 | 12 | 44 | 33 | 44 |
| N + G2-soft + NRYD | 35/44 | 0/44 | 36.1 | 25/6 | 15 | 43 | 28 | 9 |

## Per route: completed of 4, moving RMS median mm

| route | contact-aware N | N + NRYD | N + G1 + NRYD | N + G2 + NRYD | N + G2-soft + NRYD |
|---|---|---|---|---|---|
| crater_rim_climb | 4/4, 50 | 4/4, 50 | 3/4, 71 | 3/4, 41 | 2/4, 73 |
| crater_rim_descent | 3/4, 108 | 3/4, 108 | 3/4, 75 | 3/4, 59 | 3/4, 63 |
| lava_crossing | 0/4, 55 | 0/4, 55 | 0/4, 22 | 0/4, 51 | 1/4, 51 |
| moderate_climb | 4/4, 60 | 4/4, 60 | 4/4, 35 | 4/4, 25 | 3/4, 36 |
| plain_circle | 4/4, 42 | 4/4, 42 | 4/4, 28 | 4/4, 17 | 4/4, 21 |
| plain_fast | 4/4, 46 | 4/4, 46 | 4/4, 39 | 4/4, 31 | 4/4, 34 |
| plain_figure8 | 4/4, 44 | 4/4, 44 | 4/4, 33 | 4/4, 40 | 4/4, 22 |
| plain_patrol | 4/4, 60 | 4/4, 60 | 4/4, 43 | 4/4, 30 | 3/4, 40 |
| plain_traverse | 4/4, 47 | 4/4, 47 | 4/4, 31 | 4/4, 25 | 4/4, 23 |
| plain_traverse_shell | 4/4, 46 | 4/4, 46 | 4/4, 29 | 4/4, 27 | 4/4, 27 |
| steep_descent | 2/4, 75 | 2/4, 75 | 1/4, 73 | 1/4, 54 | 3/4, 90 |
