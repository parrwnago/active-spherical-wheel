# What the poster results mean

The first three results below come from the completed I-116 analysis. The new
recovery experiment is I-117; its numerical results must come from the saved
campaign report, not from the proposed grid or this explanation.

**Local LQR stability:** we checked the controller's simplified equations near
80 different wheel poses. In the parts of those equations that the controller
can influence, small balance and tracking errors eventually die away. An
individual error can briefly grow before it settles. These were
80 model calculations, not 80 large-tilt recovery trials. The robot is allowed
to finish facing a different direction, and a rotating shell does not have to
return to its original material angle. We therefore cannot say every part of
the full state returns to one exact starting value. These checks also do not
tell us how far the robot can lean before it loses the ability to recover.

**Contact-estimation accuracy:** we compare the estimated ground-contact point
with the point reported by the simulator. The 2.11 mm RMS error is a typical
error measure that gives extra weight to occasional large mistakes; it is not
a maximum error. Separately, at about 99 out of every 100 logged loaded moments,
the estimator names the correct main load-bearing shell or belt. Near a change
of support, this becomes about 93 out of 100. Identifying the main support does
not mean identifying every simultaneous contact correctly. The observer was
given ideal simulated motion measurements, so this is not yet a result from
noisy sensors on a real robot.

**Preview performance:** the controller looks a short time ahead to prepare an
incoming shell or belt. Among 282 sampled queries where an unloaded part really
was loaded at the checked future time, preview caught 122: about 43%. Keeping
the current geometry unchanged caught only 27: about 10%. Preview also gave
68 false alarms, compared with 22 for unchanged geometry. Thus preview catches
more upcoming contacts in that comparison, but it is not always right. The
43% figure is the fraction of real upcoming activations caught, not overall
prediction accuracy. Holding the current estimated load caught more, 151,
but produced 233 false alarms; that alternative has a different tradeoff.
These are correlated samples of one simulated trip, not 282 independent trips.

**Region of attraction:** this asks, “From which starting positions and speeds
can the robot bring itself back to a balanced, settled condition?” A robot
leaning 4 degrees while nearly still may recover; the same lean while rapidly
falling outward may not. Which shell or belt is on the ground matters too.

The practical experiment starts the robot at many specified tilt/rate values
and lets the unchanged controller try to recover. Roll and pitch are two
perpendicular lean directions; roll rate says how fast that lean is changing.
A point counts as settled
only if the robot stays upright and, throughout the final two seconds, is
within 0.5 degrees of upright, within 20 mm of its goal, moving horizontally
slower than 20 mm/s and rotating slower than 0.05 rad/s. A robot that survives
but keeps drifting or spinning is shown separately from a successful recovery.
Setup failures and trials not run are also shown separately.
These are body-balance and position requirements. Internal shaft/shell speeds
are reported separately; passing does not mean every internal state has become
stationary or returned to its original value.

This produces a **measured 10-second recovery map**. It is a useful empirical
estimate on the tested two-dimensional slices. It does not prove that every
untested start between the dots will recover, or that the same region applies
on rough terrain. These recovery trials use a flat floor and Earth gravity
(9.81 m/s²), even though the broader poster uses Mars terrain as its setting.
A mathematical region-of-attraction guarantee requires an
additional argument covering all states in the claimed set.
