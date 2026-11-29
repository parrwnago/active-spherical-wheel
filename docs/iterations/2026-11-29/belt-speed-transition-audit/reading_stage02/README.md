# Additional tracked reading copies

[Four-page audit PDF](I107-belt-speed-transition-audit.pdf) and
[native-only plot PDF](native_belt_handoff.pdf) are exact copies of the closed
local I107 reading artifacts, added so a teammate can read them after cloning.
[Manifest](manifest.json) hashes these copies; the original curation receipt
is retained alongside them. The original six-file curation, source archive,
manifest and local review ZIP are unchanged.

The parent README's command sequence is a historical reproduction recipe.
Its scripts use fixed stage-directory names and deliberately refuse existing
destinations. Restore source and bound dense inputs into a separate checkout
with fresh output directories; do not remove or overwrite the sealed stages
in this workspace. See the dated reproduction guide for the independent root
check that accepts an explicit new destination.

The parent README records a possible 3m/s² total-speed slew trial as a numerical
assumption. It was not implemented or tested. The root review recommends a
total final belt-B speed counterfactual first to isolate more of the active
belt contribution, then evaluate contact-aware smoothing if justified. Both
remain proposals; zero commanded speed retains contact friction and braking.
Neither a causal percentage nor a robust fix follows from the present audit.

Kinematic qualification: negating the tangential belt material velocity gives
the belt-only equivalent pure-translation contribution. Complete no-slip root
motion also includes body rotation and joint motion; the plotted command
contribution is not a full predicted or measured root velocity.
