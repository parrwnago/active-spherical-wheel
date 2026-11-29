# Combined guidance for native N: the combined controller plans the trajectory, native N executes it

> This branch (`bgong/native-g1-nryd`) replaces the repository README with the combined-guidance
> controller write-up below. The original project README is on `main`:
> https://github.com/parrwnago/active-spherical-wheel/blob/main/README.md

Status: **implemented as opt-in controllers and evaluated in MuJoCo (46 jobs plus
perturbation replicas) and in the Gazebo ERC Mars yard (44 runs per arm). The
default controller is unchanged.**

**The idea.** The combined (DH-preview) controller tracked better than native N
on several routes, but it was less robust whenever it took over control. So
here it no longer commands anything:

- **combined → native N:** the combined controller's task guidance, i.e. the
  velocity and acceleration it would track itself, is handed to native N as
  N's reference trajectory;
- **unchanged in N:** N's own observer, LQR, unload fade and clipping execute
  that reference and keep the wheel up;
- **NRYD:** a small rest-yaw brake that stops the leftover platform spin after
  the path ends;
- **information:** the same as N, with no terrain map.

The recommended configuration is **G1 + NRYD**: combined velocity guidance while
moving, plus the yaw brake at rest.

**Evidence:**

- MuJoCo, every run:
  - [guidance + NRYD](docs/iterations/2026-11-29/combined-guidance/results/mujoco_guidance_nryd.md)
  - [guidance vs DHP-01](docs/iterations/2026-11-29/combined-guidance/results/mujoco_guidance_vs_dhp01.md)
  - [NRYD alone](docs/iterations/2026-11-29/combined-guidance/results/mujoco_nryd.md)
  - [DHP-03 sampling](docs/iterations/2026-11-29/combined-guidance/results/mujoco_dhp03_sampling.md) and its [faster replanning](docs/iterations/2026-11-29/combined-guidance/results/dhp03_fast_replan.md)
- [Perturbation replicas](docs/iterations/2026-11-29/combined-guidance/results/replicas.md)
- [Mars yard, per route](docs/iterations/2026-11-29/combined-guidance/results/mars_yard.md)
- [Manifest of sources and local runs](docs/iterations/2026-11-29/combined-guidance/manifest.json)

## Results first

### MuJoCo mobility benchmark

The benchmark is 46 jobs: 10 cases, terrain seeds 7/1/2/3/4, start phase
+0.30 rad, original gates. Every arm uses the same information as N.

| configuration | physical stops | passed | moving RMS median | paired RMS vs N: lower/higher (p) | replicas passed (of 100) |
|---|---:|---:|---:|---|---:|
| native N | 0 | 35/46 | 20.3 mm | n/a | 56 |
| **N + combined velocity guidance (G1) + NRYD** | **0** | **43/46** | **8.0 mm** | **44/2 (3e-11)** | **94** |
| N + G1 only | 0 | 40/46 | 7.8 mm | 44/2 (3e-11) | 74 |
| N + soft capture guidance (G2-soft) + NRYD | 0 | 42/46 | 8.1 mm | 44/2 (3e-11) | 89 |
| N + capture guidance (G2) + NRYD | 0 | 15/46 | 7.2 mm | 46/0 | 39 |
| N + NRYD only | 0 | 44/46 | 20.2 mm | 24/21 (0.77) | 93 |
| *earlier: DHP-01, combined in control, terrain map* | 2 | 36/46 | 17.5 mm | 33/11 | n/a |
| *earlier: DHP-02, combined in control, no map* | 5 | 32/46 | 22.6 mm | 23/18 | n/a |

- **Tracking:** G1 + NRYD cuts the median tracking error from 20.3 to 8.0 mm,
  with no falls and no terrain map. It is more accurate than the map-based
  DHP-01 in 38 of 44 jobs.
- **Where it gains most:** the largest gains are in N's weakest cases.

  | case | N | G1 + NRYD |
  |---|---:|---:|
  | hills_eight_directions | 53 mm (2/5 passed) | 23 mm (5/5) |
  | rough_side_to_side | 31 mm | 13 mm |
  | slick_figure8 | 20 mm | 7 mm |

- **Extra start phases** (rough_figure8 s7, −1.00 and +0.90 rad): G1 + NRYD
  passes both at 7.6 and 6.6 mm; N is at 21–22 mm.
- **Remaining G1 + NRYD failures:** one tracking failure on bank_circle s7
  (`p95`, `max`, `attitude`) and two `settled` failures (hills_circle_cw s3,
  rough_side_to_side s4).
- **Capture guidance (G2):** the guidance also feeds the position and velocity
  error back into the acceleration, which N turns into lean. It saturates inputs
  (23 of 46 jobs). The softer version (1 rad/s, 0.3 m/s² instead of 2 rad/s,
  0.6 m/s²) fixes that.

![Every version on hills_eight_directions seed 7](docs/iterations/2026-11-29/combined-guidance/media/mujoco_hills8_s7_versions.gif)

*N's worst tracking case. Left: the whole route. Top right: a window that
follows the reference point. Bottom right: tracking error. The legend RMS is
the error after the start; it differs slightly from the official moving RMS.*

### Gazebo ERC Mars yard

The setup is upstream's 11 routes, 4 start phases and gates, with
contact-aware N settings; each job runs in a fresh process.

| configuration | completed | passed all gates | moving RMS median | more accurate than N in | `attitude` gate failures |
|---|---:|---:|---:|---|---:|
| contact-aware N | 37/44 | 4/44 | 52.3 mm | n/a | 32 |
| **N + G1 + NRYD** | 35/44 | 4/44 | **32.1 mm** | **30 of 33** | 37 |
| N + G2-soft + NRYD | 35/44 | 0/44 | 36.1 mm | 25 of 31 | 43 |
| N + G2 + NRYD | 35/44 | 0/44 | 29.2 mm | 30 of 34 | 44 (all 44 also fail `saturation`) |
| N + NRYD only | 37/44 | 3/44 | 51.7 mm | 5 of 7 | 32 |

- **Tracking on Mars:** the error falls from 52.3 to 32.1 mm, with gains of
  20–45 % on every plain route.
- **The cost:**
  - *Two more falls:* G1 + NRYD falls twice more than N, both on steep ground
    (crater_rim_climb 3/4 completed against 4/4, steep_descent 1/4 against 2/4).
    Two falls in 44 is a small count; perturbation replicas on these routes have
    not been run.
  - *More `attitude` failures:* following the guided trajectory leans the wheel
    more, and on this rough terrain the 8° attitude limit is exceeded more often.
    So the all-gates pass count stays at 4/44.

![Mars yard plain_patrol](docs/iterations/2026-11-29/combined-guidance/media/mars_plain_patrol_versions.gif)

## The path here

```mermaid
flowchart TD
    N["native N: measured-contact feedback<br/>0 stops, 35/46, 20.3 mm"]
    D1["DHP-01: combined controller IN CONTROL<br/>+ heading/traction/graze layers, terrain map<br/>2 stops, 36/46, 17.5 mm"]
    D2["DHP-02: same, map replaced by N's observer<br/>5 stops, 32/46, 22.6 mm (ties N)"]
    D3["DHP-03: combined sampler in control + observer<br/>15 stops, 21/46"]
    A["analysis: in control, prediction plus hard switching<br/>is less robust than N's measured feedback;<br/>but combined's references do track better"]
    G["combined GUIDES, N executes:<br/>combined velocity guidance (G1) as N's reference<br/>0 stops, 40/46, 7.8 mm"]
    R["+ NRYD rest-yaw brake for N's end-of-run spin<br/>0 stops, 43/46, 8.0 mm; Mars 52 → 32 mm"]
    N --> D1
    D1 -- "the robot has no terrain map" --> D2
    D2 -- "can prediction plus feedback beat N?" --> D3
    D3 --> A
    A -- "keep combined's trajectory, drop its control" --> G
    G -- "remaining failures: yaw spin at rest" --> R
```

| step | idea | difference from N | result vs N | lesson |
|---|---|---|---|---|
| N | Feedback on measured contact (momentum observer, flat LQR library) | n/a | 0 stops, 35/46, 20.3 mm | robust, but loose tracking and yaw spin at rest |
| DHP-01 | Combined controller in control, plus heading, traction and graze layers | replaces N, uses a terrain map | 2 stops, 36/46, 17.5 mm | better tracking, needs the map, falls more |
| DHP-02 | DHP-01 with N's observer instead of the map | replaces N | 5 stops, 32/46, 22.6 mm | without the map it only ties N; slick falls in a third of replicas |
| DHP-03 | Combined sampler (MuJoCo roll-outs) in control, with observer feedback | replaces N | 15 stops, 21/46 | the friction estimate is wrong both ways; plans take 1.6–4.6 s; faster replanning does not help |
| **G1** | **Combined's velocity guidance as N's reference; N executes** | **reference only** | **0 stops, 40/46, 7.8 mm** | the trajectory knowledge transfers without the robustness cost |
| G2 | Combined's capture acceleration as well | reference only | 4/46 (saturation) | too aggressive for N's lean; soft version fine |
| NRYD | Free-shell yaw brake after the path | rest only | 44/46, 20.2 mm | fixes N's end-of-run yaw spin |
| **G1 + NRYD** | both | reference + rest brake | **0 stops, 43/46, 8.0 mm** | recommended |

## How it works

```text
path (xy, v, a)
   |
   v
combined task guidance (stateless; same as the combined controller's own target)
   G1: v_ref = v + clip(2 rad/s * (xy - position), 0.06 m/s),  a_ref = clip(a, 0.6 m/s^2)
   G2: v_ref as G1,  a_ref = clip(a + w^2 (xy - p) + 2 zeta w (v - velocity), a_max)
   (only while the path moves; N's own reference at rest)
   |
   v
native N, unchanged: observer -> support/normal -> lean reference from a_ref ->
rolling allocation from v_ref -> flat LQR -> unload fade -> clipping
   |
   + NRYD after the path has stopped: free-shell yaw damping,
     with N's yaw-rate and free-shell speed errors zeroed, cap 10 rad/s
```

The guidance is a pure function of the current position, velocity and path,
so the combined controller does not run in the loop and has no internal state
to drift. Code:
[combined_guidance.py](src/spherical_wheel/dh_preview/combined_guidance.py),
[native_heading.py](src/spherical_wheel/dh_preview/native_heading.py).

### NRYD in one paragraph

After the path stops, N leaves the platform spinning at 0.08–0.25 rad/s, which
fails `settled`. N's LQR cancels any torque added to the free shell: measured,
+0.0100 N m against −0.0101 N m added. This is the conflict upstream suspected
in I-75. At rest NRYD therefore zeroes the LQR's yaw-rate error and the free
shell's speed error, adds upstream's damping torque (0.06 N m s/rad, at most
0.15 N m), and hands a free shell faster than 10 rad/s back to N. On its own it
is a brake, not a tracking improvement. Its version history (v1 replaced the
whole free-shell command; v2 is the one above) and its Mars rows are kept in
the results.

## Limitations

- **Steep ground on Mars:** two extra falls in 44 runs; perturbation replicas on
  those routes are still to run.
- **Attitude:** the guided trajectory leans more, and the Mars `attitude` gate
  fails more often (37 against 32).
- **When NRYD engages:** it keys on the reference, not on a "path finished"
  signal, so it also acts in final slow approaches and in pauses of 0.5 s or
  more.
- **Simulation only:** exact state and an exact observer model; no sensor-noise,
  bias or delay tests, no hardware.
- **Gazebo run order:** upstream's Mars runner reuses one Gazebo workspace per
  worker, so results depend on job order. The scripts here run each job in a
  fresh process.

## Reproduction

```bash
# MuJoCo (repository root)
MUJOCO_GL=egl python scripts/run-dh-preview-mobility.py --arms hardware guided_velocity_nryd --seeds 7 1 2 3 4 --workers 8 --output results/guided/seeds
MUJOCO_GL=egl python scripts/run-dh-preview-replicas.py --arms hardware guided_velocity_nryd --cases <10 cases> --seeds 7 1 2 3 4 --replicas 2 --output results/guided/replicas
python scripts/compare-dh-preview-arms.py --runs results/guided/seeds --arms hardware guided_velocity_nryd --output results/guided/comparison
# Gazebo Mars yard, inside the asw-gz environment (GAZEBO.md)
python scripts/run-nryd-mars.py --workers 8 --phases 0.3 0.9 2.2 -1 --arms terrain_aware terrain_aware_g1_nryd --output results/gazebo/mars_guided
# GIFs
python docs/iterations/2026-11-29/nryd-controller/make_iteration_gif.py --title "..." --output media/x.gif --run "label=rollout.npz" ...
```

Earlier records: [DHP-01](docs/iterations/2026-11-28/dh-preview-controller/README.md),
[DHP-02](docs/iterations/2026-11-28/dh-preview-map-free/README.md).
