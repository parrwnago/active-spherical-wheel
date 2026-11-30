# I-115 — underside contact view for the Mars demonstration

The full contact-view companion and normal-speed clip are complete. Field/frame
audit, full decode and actual encoded-frame review pass. No new simulation or
controller change occurred. The original I-114 videos and archives remain intact.

The companion keeps the recorded Mars demonstration on the left and replaces
the map with a close underside view on the right. The full 2× movie follows
the same clock and includes the complete goal hold. The normal-speed 600–630 s
contact clip shows the previously identified correction window; its selection
is explicitly after outcomes.

| Product | Duration | Video |
|---|---:|---|
| Complete contact companion, 2× | 8 min 51.4 s | [Watch full video](../../../../results/mars_contact_companion_20261130/publication/full_stage01/mars_contact_full_2x.mp4) |
| Contact diagnostic, 1× | 30.05 s | [Watch](../../../../results/mars_contact_companion_20261130/publication/normal_diagnostic_stage01/mars_contact_diagnostic_1x.mp4) |

[Encoded-frame preview](evidence/results/mars_contact_companion_20261130/publication/full_encoded_review_stage01/encoded_03038.png)
· [Active near-edge preview example](evidence/results/mars_contact_companion_20261130/publication/full_encoded_review_stage01/encoded_00031.png)

The intended legend separates three kinds of information:

| Marker | Meaning |
|---|---|
| Green circle | Saved simulator contact centre, weighted by normal load within a drive patch |
| Magenta cross | Observer-based inferred contact centre |
| Solid-outline yellow diamond | Reconstructed geometric support candidate, predicted exposed |
| Dashed-outline yellow diamond | Active near-edge preparation candidate, NOT predicted exposed |

Actual and inferred contact centres can lie close together while assigning
load to different shell/belt patches. The panel therefore also shows patch
names and load shares. Saved patch means are not the complete collision-point
cloud, and a virtual preview candidate is not a proven future loaded contact.

The preview uses constant current velocity and the estimated local ground
plane, up to 120 ms ahead. Native code evaluates four virtual patch supports,
each at its own selected time. Preparation weights are not contact
probabilities. Future candidate locations will be mapped through their patch
coordinates onto the current robot for display, with that mapping stated in
the legend. The underside diagram uses the current root/body frame; the left
scene retains the original world motion.

For a saved world point, the display removes the current platform translation
and rotation: `p_body = R_now.T @ (p_world - x_now)`. A preview point first moves
from its future patch frame into that same patch's current pose:
`p_mapped = T_patch_now @ inverse(T_patch_future) @ p_future` (homogeneous
coordinates). The display then applies the current platform transform above.
This shows the future contact region on the current mechanism, rather than
claiming the future world contact has already occurred. The selected time and
patch remain visible in the table.

Preparation can start while a patch is still near its exposure boundary. A
dashed marker therefore represents a virtual support point that may lie
outside that patch's exposed band. It shows preparation activity, not a new
contact. Inactive unexposed supports may be omitted to keep the view legible.

The green patch means and their combined centre can lie inside the ideal
sphere because they average several solved contact positions. X-ray glyphs
keep these points visible without moving them to the outer surface. No
unrecorded pressure peaks or individual collision points are invented.

The source recording is the single I-114 native LQR, momentum-observer,
inferred-contact-feedforward and local geometric-preparation run. It completes
59.17 m and settles at the goal, with 7/12 application checks passing. The
visualization does not change those results or establish the cause of its
large corrections. Exact simulated contact truth is used only for comparison.
[Original route and scientific results](../../2026-11-29/mars-long-demonstration/README.md).

The audit validates all 5,714 unique displayed rows. Native preview sample
times match a direct band-margin selector exactly, and saved preparation
weights agree within 1.78e−15. The future-to-current patch mapping preserves
local coordinates, radius and exposure band within 4.4e−15 m. Reconstructed
observer points/loads match the LOGGED observer fields; this is reconstruction
parity, not accuracy against truth. The full original recording has no empty
estimated-record rows or positive fork contact loads.

At 607.6 s, truth assigns 14.48 N to belt A while the observer assigns 17.31 N
to shell A, despite only 1.47 mm between their equivalent points. This is a
recorded example of point position versus drive/load assignment. It does not
prove the cause of the later motion burst.

Both workers close with observed exit0. All 5,915 encoded frames decode:
5,314 full frames (5,264 recorded poses plus50 outcome-card frames) and601
normal frames. The derived data have5,714 unique rows because excerpts overlap;
these are display inventories, not additional experiments. The original left
scene is reused pixel-for-pixel as compositor input; the new H264 encoding is
lossy. Actual decoded frames were reviewed, including near-edge preparation,
the correction window, exact terminal and outcome card.

[Field definitions and timing](evidence/results/mars_contact_companion_20261130/audit/FIELD_MAP.md)
· [Reconstruction audit](evidence/results/mars_contact_companion_20261130/audit/derived_stage01/report.json)
· [Final marker-selection qualification](evidence/results/mars_contact_companion_20261130/protocol/render_selection_qualification_stage01.json)
· [Independent frame/overlay review](evidence/results/mars_contact_companion_20261130/verification/report.json)
· [Decode QA](evidence/results/mars_contact_companion_20261130/publication/qa_stage01/report.json)

The field audit retains its original exposed-candidate mask. The later marker
qualification adds dashed active/unexposed candidates to the final display;
it changes neither the derived points nor the native preparation algorithm.
The earlier layouts, camera/projection checks, absolute-path launch setup
correction and review-helper schema correction remain preserved.

[Shareable presentation ZIP](../../../../results/I115-Mars-contact-companion-presentation-20261130.zip)
contains both MP4s, selected stills, field/audit notes, new source and the
6.18MB derived point payload at `data/points.npz`. Videos/dense arrays are local;
compact reports, stills and [exact new sources](exact_new_sources.tar.gz) are
tracked. [Preservation receipt](preservation_receipt.json) and
[delivery receipt](delivery_receipt.json) identify verified inventories/hashes.
The old I-114 physical source, original left-scene movies, model meshes and raw
NPZs remain separately identified by original path/hash; they are not recopied
into this companion package. Copied repository-note links refer to the checkout.

Compact preservation contains132 files (9,229,968 bytes), eight selected
images and57 verified new-source/configuration archive members. All143 final
manifest bindings were checked before choosing representative stills; the33
duplicate/unselected PNGs remain at their original local paths. The archive is
94,799 bytes, SHA-256
`f64205a8f9b7493576ac249d58d791937c3da50e290168a7c0edaa21b1095cac`.
There are229 reused source/data bindings and three protected older archives.
These counts describe preservation, not tests. The initial layout image and
every stage's report/tested source retain the unsuccessful display iterations.
[Independent preservation review](preservation_review.json) rechecks all132
compact files,57 source members and the new available document links. The
later review script/report sit outside the fixed source-archive inventory.

The display uses MuJoCo, Pillow and imageio/FFmpeg; the recorded physical plant
is Gazebo Harmonic/DART. Codex assisted the audit, rendering implementation,
verification and documentation. The authors should explain the marker frames
and preview limitations when presenting the footage.

To render a fresh copy in the existing complete environment, retain all bound
source/model/video/payload paths. Run from the repository root and use absolute
output/GO paths, as required by the provenance helper:

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH -u LD_PRELOAD \
  PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl \
  build/tools/bin/micromamba run -p build/gazebo-env python -B \
  results/mars_contact_companion_20261130/media/render.py encode \
  --product full --out "$PWD/results/replay_I115_contact_full" \
  --root-go "$PWD/results/mars_contact_companion_20261130/protocol/root_media_go_stage01.json"
```

This reuses the recorded source and historical visualization scope; label a
new rendering as a later copy. Do not overwrite a sealed output or regenerate
its historical registration. `--product normal_diagnostic` renders the1×clip
into another fresh output directory. Restore the ZIP's derived data to its
registered original path when needed. The presentation ZIP is not a complete
simulator environment; rendering requires the separately recorded I-114 model,
source movies and canonical Python/MuJoCo stack. No Gazebo run is needed.
