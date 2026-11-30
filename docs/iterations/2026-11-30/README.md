# Research presentation notes — 2026-11-30

**I-115: an underside contact-view companion for the long Mars tour.**
[Status, marker meanings and evidence](mars-contact-companion/README.md).
The user requests replacing the demonstration map with a close robot underside
view showing actual simulated contact, observer-estimated contact and native
geometric preview candidates. This is a saved-data visualization, with no new
physics or changes to the retained controller.

Keep simulator truth, equivalent inferred contact and reconstructed preview
separate in the presentation. A close point alone does not verify correct
shell/belt load assignment. Native incoming-drive preparation is constant-
velocity geometry on the current estimated plane, at most 120 ms ahead; it
is not a dynamic or terrain-aware contact forecast. Preparation weights are
not contact probabilities. Marker frames, validity and selected future times
must be explicit.

The original I-114 demonstration and its 7/12 checks remain unchanged. Its
failed peaks and complete goal hold stay visible. The contact clip at 600–630 s
is an explicitly posthoc view of the previously identified correction window,
not an additional controlled experiment or causal test.

The field/frame audit and final layout smokes pass. Native preparation weights
reconstruct to within1.78e−15; this is reconstruction parity, not contact
accuracy. At607.6s the saved equivalent points differ by1.47mm, yet truth loads
beltA14.48N while the observer assigns shellA17.31N. Use this as an example of
why point position and drive/load assignment are separate. It does not isolate
the cause of the later burst.

Root's6.2s smoke also shows native near-edge preparation before exposure:
beltA blend0.64 at120ms is dashed/EDGE. The final display includes such
unexposed active candidates rather than hiding them with an exposed-only mask.
Earlier layout stages and the absolute-path launch correction are preserved.
The full5314frame/8min51.4s companion and601frame/30.05s diagnostic close
with observed worker exits0. All5915frames decode, and root reviews actual
encoded near-edge/correction/terminal/outcome views. This is one old simulation
with overlapping visual products. New compact/source evidence and a shareable
video/derived-data ZIP preserve the iteration. No new Gazebo episode occurred.
