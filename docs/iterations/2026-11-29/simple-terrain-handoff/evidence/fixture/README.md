# I-109 simple terrain fixtures

This directory defines new analytic fixtures, not a repeat of the Mars yard.
All three maps use **mesh ground at the same nominal10mm spacing**, the same
nominal friction0.70 and the same straight+x route. No runtime/core/default
source is modified. `terrain_route.py` supplies `make_terrain`,
`terrain_from_spec`, `make_route`, `world_options` and `read_obj_mesh`.

The exact compact C2 window has knots x=[.25,.45,.75,.95]m. It rises smoothly
from0 to1, stays1, then falls smoothly to0. Flat control is zero height.
Ramp slope is tan(6deg) times this window; integrating it gives exactly flat
approach and a horizontal exit plateau52.552mm above the start. Bank height is
y*tan(6deg)*window(x), giving a level centerline and6deg maximum transverse
grade there. Transition derivatives off centerline also create longitudinal
slope: the sampled full slope reaches8.962deg within the±.15m route corridor.
Neither the nominal6deg bank parameter nor a single-contact model is asserted
as a global bound over the broader physical mesh.

The route is the existing ReferencePath cruise profile:1.2m at.06m/s, initial
hold1s, speed ramps1.5s, moving duration21.5s, planned stop22.5s and10s final
hold, total32.5s. Initial shaft−1rad and body yaw0 are study settings. Visual
bounds[-.3,1.5,-.4,.4]m plus the existing.3m Gazebo padding give physical
mesh[-.6,1.8,-.7,.7]. Fixed collision-depth setup points are9 stations
[0,.25,.35,.45,.6,.75,.85,.95,1.2]m×y[0,−.1,+.1]m,27 total.

`SimpleTerrain.evaluate` is authoritative for the analytic mirror and physical
mesh samples. Its exact gradients/Hessians, friction and closest points are
available through the existing Terrain API. Nonflat metadata deliberately uses
a custom feature type: generic Terrain.from_spec raises instead of silently
substituting flat ground. Use this fixture's strict `terrain_from_spec`.

`validation_stage01` binds source before geometry and passes static derivative,
normal, nearest-point, roundtrip, friction, physical/visual mesh and modelcompile
checks. It constructs files and compiles MuJoCo models, without a Gazebo server
or dynamics steps. Physical meshes remain piecewise planar: sampled corridor
height/normal differences from the analytic surface are0/0 on flat,
12.279µm/.280923deg on ramp and41.273µm/.967591deg on bank. Vertex height
rounding is below.05µm. Those sampled maxima are not continuous error proofs.
The corridor's sampled concave radii are infinity(flat),1.019m(ramp),.430m(bank),
all above1.15*.12m; the wider bank mesh fails that radius margin and remains
explicitly flagged. This does not establish exactly one solved physical contact.

The first static compile used the analysis .venv/MuJoCo3.16. The separate
`canonical_compile_stage01` binds and loads the same existing models using the
actual Gazebo environment, checks identical radius/friction/state dimensions,
and records its package versions. Neither stage is a robot episode or a new
contact-solver experiment. Later Gazebo collision-depth setup checks belong to
their recorded physical runs.

`canonical_mesh_stage01` independently regenerates the three physical mesh
files under the actual Gazebo Python3.12.16/NumPy1.26.4 environment and proves
byte identity with the analysis-generated meshes. `mesh_expectations.json`
binds those bytes/specs/bounds/resolution. The setup-only
`mesh_contract.verify_generated_mesh` must reject a runtime world's changed
mesh or metadata before its episode. Five focused guard contracts cover all
three canonical maps and deliberate resolution/byte mismatches; these are not
additional physical episodes or duplicates of the44static geometry checks.

```bash
.venv/bin/python results/simple_terrain_handoff_20261129/fixture/validate.py \
  --output results/simple_terrain_handoff_20261129/fixture/reproduce_static_01
```

Use a fresh output. `check_canonical_model.py` intentionally binds the original
`validation_stage01` generated files; preserve that layout for its load-only
reproduction. Generated world_info files identify exact physical OBJ files.
Display helpers must preserve their top vertices/faces if a display-only skirt
is added. Static validation and source freeze do not authorize physics.
