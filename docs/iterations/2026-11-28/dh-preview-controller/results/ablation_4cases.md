# Development ablation: 4 cases x 5 terrain seeds (20 jobs), same harness

Each row adds one layer. Same jobs, start phase +0.30 rad, original gates. Paired RMS uses jobs both arms completed.

| configuration | completed | stops | passed | moving RMS median mm | vs original DH preview: lower/higher (p) | vs hardware: lower/higher (p) |
|---|---:|---:|---:|---:|---|---|
| GitHub hardware (default) | 20/20 | 0 | 14/20 | 30.5 | 11/6 (0.332) | n/a |
| Original combined DH preview | 17/20 | 3 | 11/20 | 28.9 | n/a | 6/11 (0.332) |
| Combined MuJoCo sampling | 17/20 | 3 | 11/20 | 19.6 | 10/5 (0.302) | 11/6 (0.332) |
| DH preview + heading v2 | 18/20 | 2 | 10/20 | 20.5 | 13/4 (0.049) | 12/6 (0.238) |
| heading v2 + traction guard | 18/20 | 2 | 14/20 | 18.5 | 14/2 (0.004) | 16/2 (0.001) |
| DHP-01: v2 + traction + graze avoidance | 19/20 | 1 | 15/20 | 23.3 | 13/3 (0.021) | 15/4 (0.019) |
