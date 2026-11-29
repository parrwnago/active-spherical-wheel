# I-99 complete-route and gap comparison media

- [N/H full0–133s at2×](full_stage01/eight_N_H_full_2x.mp4):1331frames,66.55s, includes actual123–133s goalhold.
- [N/G/H fixed27–45s at1×](gap_stage01/eight_N_G_H_gap_1x.mp4):361frames,18.05s.

All1692 encoded frames decode and their recorded clocks agree. Fiveencoded
stills were visually inspected. Every rawmodel check passes with fourrobot
bodies and111relevant geometries. At45s, G's lastnewcommand isUNHELD while
N/Hcommands have following recorded holds. At133s both N/Hnewcommands are
UNHELD. No Gposes are invented after45s. The separately tested poststopblack
panel policy is retained; no actual arm required it. See
[visual review](visual_review.json) and eachstage metadata/schedule.

The [initial selection](selection_stage01/selection.json) was retained. A
[path-only receipt](selection_stage02/planned_pair_paths.json) selects freshG
with its historical79field proof. Concrete renderer source was separately
registered in stage01, then [stage02](registered_source_stage02/registration.json)
only improves wording/spacing after synthetic QA. Both implementations were
frozen before newoutcomearray reads. These implementation freezes are not
claimed to precede physics unless their actual timestamps establish that; the
earlier cuts/panelstop specification was declared separately.

“Raw normal” means the original native ContactEstimator output before H's
extra0.2s control conditioning, not an unfiltered sensor reading or terrain
truth. Raw/control-base/used target up errors and target tilts are distinct,
as is error to the saved N target at the same clock. The holdingdelta compares
H's conditioned versus raw-normal static holding at H's own current state,
not independent force-causal shares. G's oldpostureoffset remains explicit.

Physical pressures are last-solve diagnostics, not full5ms force averages.
Preceding actual motor/belt inputs are separate from each new command. Same
experimental operating caps are [1.5,0.6,0.6]Nm and0.60m/s belts; original
gain-design belt cap remains0.30m/s. Heading stays free.

Gazebo/DART generated the recordings. MuJoCo only displays their poses with
dynamics calls forbidden, using a fixed shared world-up camera. No cuts
change after outcomes and no acceptance/default claim is made. Close goal
position in a frame does not prove the required final2s rotation settling.
