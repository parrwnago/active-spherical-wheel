# I-100 registered full/event comparison media

- [Full0–45s at2×](full_stage01/straight_native_vs_Z_full_2x.mp4):451frames,22.55s.
- [Fixed20–24s event at1×](event_stage01/straight_native_vs_Z_event_1x.mp4):81frames,4.05s.

[Source/selection registration](registered_stage01/registration.json) was
frozen at05:50:27.750UTC before the N arm's before-physics receipt at
05:50:41.762UTC and before any new array reads. The initial pre-registration
f-string syntax failure is retained under `development/setup_stage01/`;
its corrected source was frozen before all rendering. No cuts changed after
outcomes. The independent verifier was registered after N launch but before
new arrays, separately from this media freeze.

Both original straight−1rad/yaw113° recordings reached45s. The full movie
includes the actual35–45s goal hold;45s newcommand is UNHELD. The registered
partial-display policy remains preserved and was not invoked. All532encoded
frames decode; fourencodedstills were visually reviewed. Both rawrobot
geometry checks pass (fourbodies,111geometries) and allpose/clocks match.
[Visual review](visual_review.json) and stage metadata bind the exact inputs.

The probe removes only LQR output on beltB in[20.590,21.000)s before native
preparation/fade/clipping. Raw LQR and rollingfeedforward remain separately
visible, as do the effectivepost-sync mask and previous actually held inputs.
Pressure is last-solve sampling, not an interval average. MuJoCo is a display
for recorded Gazebo/DART poses; integration calls are forbidden.

These are isolated causal-probe recordings, not an adopted control policy.
A close final frame does not substitute for the full final2s rotation check.
