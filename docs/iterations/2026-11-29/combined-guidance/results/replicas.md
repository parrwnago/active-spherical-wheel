# Roundoff-scale replicas (MuJoCo)

10 cases x seeds 7/1/2/3/4 x k = 1, 2; start phase 0.30 + k*1e-9 rad; original gates.

| arm | runs | physical stops | passed | moving RMS median mm |
|---|---:|---:|---:|---:|
| hardware | 100 | 0 | 56 | 20.5 |
| hardware_rest_damping | 100 | 0 | 93 | 20.9 |
| hardware_guided_velocity | 100 | 0 | 74 | 8.0 |
| hardware_guided_capture | 100 | 0 | 12 | 7.2 |
| guided_velocity_nryd | 100 | 0 | 94 | 8.0 |
| guided_capture_soft_nryd | 100 | 0 | 89 | 7.6 |
| guided_capture_nryd | 100 | 0 | 39 | 7.2 |
