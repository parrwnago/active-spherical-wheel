# Roundoff-scale replicas

Start phase 0.30 + k*1e-9 rad, k = 1..4; seeds [7, 1, 2, 3, 4]; original gates.

| case | arm | replicas | physical stops | passed | stopped replicas (seed, k, time) |
|---|---|---:|---:|---:|---|
| slick_figure8 | hardware | 20 | 0 | 18 | none |
| slick_figure8 | dh_preview | 20 | 7 | 11 | s1 k1 37 s, s1 k4 37 s, s2 k1 37 s, s3 k2 37 s, s4 k1 41 s, s4 k2 41 s, s4 k4 41 s |
| slick_figure8 | dh_preview_estimate | 20 | 5 | 15 | s1 k3 39 s, s3 k3 40 s, s4 k4 39 s, s7 k3 39 s, s7 k4 37 s |

The unperturbed runs (k = 0, from the three-arm ensemble) add: native 0 stops in 5; DHP-01 1 (s2); DHP-02 4 (s2, s3, s4, s7).
Totals over 25 runs per arm: native 0, DHP-01 8, DHP-02 9 physical stops.
Arms: hardware = native; dh_preview = DHP-01 (map); dh_preview_estimate = DHP-02 (no map).
