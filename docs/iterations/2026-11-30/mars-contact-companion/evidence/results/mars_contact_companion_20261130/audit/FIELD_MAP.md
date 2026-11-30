# I-115 contact-view data and timing

This is a visualization of the closed I-114 recording. It runs no Gazebo
episode, observer update, controller update or dynamic integration. The
`passed` audit flag establishes provenance, timing and geometric reconstruction;
it does **not** establish contact-estimator or future-contact accuracy.

The payload is `derived_stage01/points.npz`, with schema and validation in
`field_schema.json` and `report.json`. It contains 5,714 unique original control
rows: all 5,264 full-movie pose rows plus the 600–630 s normal-speed diagnostic
union. Original movie outcome cards have frame-map index `-1` and are not new
robot motion. Every pose uses the float64 precision state, not float32 replay.
Patch order is shell A, shell B, belt A, belt B; command indices are 1–4.

| Layer | Original saved fields | Meaning and display mask |
|---|---|---|
| Actual family points | `truth_patch_points_m`, `truth_patch_loads_N` | World-frame pressure-weighted centroids for each shell/belt family, from admitted Gazebo contacts. Show finite points with **family summed load > 0.05 N**. |
| Actual equivalent | `truth_equivalent_point_m` | World-frame pressure-weighted mean across the four drive families. Suppress no-load fallback points. This mean need not lie on a physical surface. |
| Observer equivalent | `exact_estimated_contact_point_m`, `exact_estimated_support_loads_N` | Logged float64 current support-locator result derived from the momentum wrench and current robot pose. Suppress the wheel-centre fallback when no estimated load exists. |
| Observer per-family points | `estimated_contact_points_m` in rollout | Saved only at float32 precision. Optional payload points reconstruct the frozen stateless locator from logged float64 state/wrench and match these saved float32 values exactly. The chosen diagram need not draw this extra layer. |
| Preview candidates | **Not saved as points or target times** | Offline reconstruction of the frozen native constant-velocity, current-local-plane preparation. Each patch selects its own future sample within 120 ms. Hollow markers are virtual candidates; positive **saved** preparation weights highlight drive preparation, not contact probability. |

Truth family centroids include all nonnegative pressure. In contrast,
`truth_patch_contact_counts` counts individual contacts above 0.05 N: the count
is not the centroid's validity mask or the number of points drawn. The diagram
does not recover the unlogged individual contact patch/pressure distribution.
`fork_load_N` excludes drive-family contacts; it is zero in all 210,520 original
rows. No positive non-drive load is hidden by this recording's four-family view.

At control state time `t`, Gazebo's contact record is the last 1 ms solver
PostUpdate result (the initial row follows the reset solve). It is logged at
the current state time, not as a 5 ms force average; there is no full 1 ms force
trace. The observer uses the preceding 5 ms applied input and state increment,
then filtered momentum residual. These different signal histories are not
evidence of a measured wall-clock computation delay.

The current observer location uses the wrench-based `SupportLocator`. The
preview plane uses the **filtered** saved estimated normal. Whenever estimated
records are nonempty, the controller sets its plane to
`(wheel_center - radius * filtered_normal, filtered_normal)`. Otherwise it holds
the last plane. The audit computes that update history across **all** 5 ms rows,
not only movie frames. I-114 has no empty estimated-record rows, so the plane
age is zero throughout; the held-history handling is nevertheless explicit.

Native preview extrapolation uses `mj_integratePos(q(t), v(t), tau)` only as
kinematics. Angular rates are the logged MuJoCo body-frame rates. The sample
count is `min(16, max(4, ceil(max(1, max(abs(v[3:]))) * .12 / .15)))`.
For each patch, native code takes the first future sample with nonnegative band
margin; if none is exposed it takes the maximum-margin future sample. This is
not always exactly `t + 120 ms`, and it predicts neither future terrain nor
future forces/load shares. The zero primary-command placeholder used for audit
calls does not affect geometry or blend weights; no command replay is claimed.

For current world points, the renderer's robot frame is
`p_body = R_root(t).T @ (p_world - c_root(t))`.
Future virtual points use a material-coordinate pullback onto the current patch:

```text
p_future_world = c_patch_future - radius * held_plane_normal
p_mapped_world = c_patch_now
               + R_patch_now @ R_patch_future.T
                 @ (p_future_world - c_patch_future)
```

Then apply the current root-frame transform above. This preserves patch-local
coordinates, sphere radius and signed band margin; it is **not** the future
world point overlaid on the current robot. Recommended label:
“Preview candidates mapped to current robot; CV/local plane ≤120 ms”.

The derived payload supplies future-world and mapped-current points, current/
future patch frames, per-patch chosen time/exposure/approach/margins/gap, saved
and reconstructed preparation weights, and display masks. Display exposed,
finite candidates; highlight only positive saved weights. An exposed candidate
can still have zero preparation weight or an excessive local-plane gap.
No-current-load fallback points stay suppressed. The final new command was
logged but unheld and is flagged explicitly.

Validation covers every one of the 5,714 requested rows, including the full
movie, loaded transitions and high-speed diagnostic. Direct band-margin
selection gives exactly the same chosen times; saved blend weights agree within
1.78e-15. Locator loads and equivalent point match logged float64 exactly;
optional per-family points match logged float32 exactly. Pullback round trip,
surface radius and band-margin errors are below 4.4e-15 m, with zero exposed
band violations. This validates reconstruction and frame arithmetic, not the
physical correctness of the estimates. All bound old data and source bytes
remain unchanged; Python ran with bytecode writes disabled.
