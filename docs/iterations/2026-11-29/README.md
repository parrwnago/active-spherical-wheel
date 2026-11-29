# Research presentation notes — 2026-11-29

**Latest: CG-01, combined guidance for native N.** The combined controller only
supplies native N's reference trajectory; N's own feedback executes it, with
no terrain map.
[Results, GIFs, flow chart and reproduction](combined-guidance/README.md).

| | MuJoCo, 46 jobs | Mars yard |
|---|---|---|
| G1 + NRYD | 0 falls, 43/46, tracking 8.0 mm | 32.1 mm |
| native N | 0 falls, 35/46, 20.3 mm | 52.3 mm |

- MuJoCo replicas pass 94/100 against 56/100.
- Costs on Mars: 2 more falls on steep ground (35/44 completed against 37/44),
  and more `attitude` failures.
- NRYD is a rest-yaw brake: N's LQR was found to cancel any added free-shell
  torque.
- DHP-03 (sampler in control with observer feedback) is rejected: 15 stops.
