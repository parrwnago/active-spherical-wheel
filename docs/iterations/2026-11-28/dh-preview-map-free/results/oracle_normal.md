# Oracle-normal diagnostic (evaluation only, not a controller)

Map-free DH preview (DHP-02) with the estimated normal replaced by the true ground normal
(`oracle_normal`), or only its component along the shell axis (`oracle_axial`). Everything else stays
map-free. Unperturbed DHP-02 outcomes for reference: slick s2/s3/s4/s7 stop, bank s4 stops.

| job | mode | outcome | moving RMS mm |
|---|---|---|---:|
| bank_circle s4 | oracle_axial | pass | 39.5 |
| bank_circle s4 | oracle_normal | completes, fails p95 | 42.5 |
| slick_figure8 s2 | oracle_axial | stop at 21.8 s | 24.5 |
| slick_figure8 s2 | oracle_normal | stop at 21.6 s | 12.1 |
| slick_figure8 s3 | oracle_axial | stop at 36.0 s | 31.8 |
| slick_figure8 s3 | oracle_normal | pass | 10.2 |
| slick_figure8 s4 | oracle_axial | completes, fails settled | 16.6 |
| slick_figure8 s4 | oracle_normal | stop at 21.4 s | 18.4 |
| slick_figure8 s7 | oracle_axial | stop at 38.0 s | 39.4 |
| slick_figure8 s7 | oracle_normal | stop at 22.2 s | 44.0 |

Single runs are below the noise floor (see README); read this only as: with the true normal the slick
falls persist on 3 of 4 seeds, so normal-estimate error is not their main cause.
