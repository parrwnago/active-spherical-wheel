"""Build the I-92 reading copy from closed saved-log audits; no new simulation."""
from pathlib import Path
from datetime import datetime, timezone
import hashlib
import json
import textwrap
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def binding(p):
    return {'bytes': p.stat().st_size, 'sha256': hashlib.sha256(p.read_bytes()).hexdigest()}


def write(p, value):
    with p.open('x') as f:
        json.dump(value, f, indent=2, allow_nan=False)
        f.write('\n')


def textpage(pdf, title, paragraphs, number):
    fig = plt.figure(figsize=(8.27, 11.69), facecolor='white')
    fig.text(.075, .95, title, fontsize=17, weight='bold', va='top', color='#153b52')
    fig.text(.075, .912, 'I-92 | 28 November 2026 | Sealed I-91 Gazebo/DART recordings', fontsize=9, color='#555555')
    y = .875
    for heading, paragraph in paragraphs:
        fig.text(.075, y, heading, fontsize=11.2, weight='bold', va='top')
        y -= .026
        lines = textwrap.wrap(paragraph, width=100, break_long_words=False)
        fig.text(.075, y, '\n'.join(lines), fontsize=10.1, linespacing=1.42, va='top')
        y -= len(lines) * .0171 + .033
    assert y > .055, y
    fig.text(.075, .035, f'Native LQR + momentum observer + contact feedforward/preview unchanged. | {number}', fontsize=8, color='#555555')
    pdf.savefig(fig)
    fig.savefig(HERE / 'summary_stage02' / f'page_{number}.png', dpi=110)
    plt.close(fig)


def main():
    out = HERE / 'summary_stage02'
    out.mkdir(exist_ok=False)
    relatives = [
        'verification_stage01/report.json', 'point_motion_stage01/report.json',
        'eight_late/completed_stage01/report.json', 'eight_late/completed_stage02/anchors.csv',
        'eight_late/completed_stage01/late_eight_event.png',
        'gap/completed_stage01/report.json', 'gap/constraint_stage01/report.json',
        'gap/completed_stage01/gap_diagnostic.png', 'straight/report.json',
        'straight/supplement_report.json', 'straight/straight_event_timeline.png',
        'summary_stage01/I92-video-observations-verified.pdf',
        'summary_stage01/build_findings_source.py']
    write(out / 'registered_inputs.json', {
        'utc': datetime.now(timezone.utc).isoformat(),
        'source': {str(Path(__file__).relative_to(ROOT)): binding(Path(__file__))},
        'inputs': {r: binding(HERE / r) for r in relatives},
        'scope': 'Reading-copy narrative and plots from closed retrospective audits. No physics, new score, tuning or acceptance change.'})
    with PdfPages(out / 'I92-video-observations-verified.pdf') as pdf:
        textpage(pdf, 'What the four video observations show', [
            ('1. Eight, 103.90 s: it is not simply a belt pushing sideways.',
             'At the saved frame, +0.3 is supported by shell B (9.84 N) and +0.9 by shell A (18.20 N). Both belts have zero recorded pressure, although the controller infers belt support. The motion into the frame used preceding belt speeds +0.373 and +0.342 m/s; the displayed new commands act afterward. Nearby samples do show real shell/belt alternation, so this is not evidence that belts never contribute.'),
            ('The sequence begins with loss of lean tracking on a shell.',
             'For +0.3, body-up error crosses 2 degrees at 102.890 s, sideways speed crosses 0.05 m/s at 103.105 s, then renewed belt pressure appears at 103.220 s. For +0.9, body-up error crosses 2 degrees at 102.565 s; the speed and belt-pressure crossings share the 102.760 s row. At the lean-error crossings the desired-up vector has changed only about 0.003 degrees since returning to shell support. This is initially the body failing to follow an almost fixed lean target, rather than a sudden requested lean change.'),
            ('2. Eight, 35.40 s: the +0.9 rad case really stalls across the gap.',
             'The two hemisphere rims carry 3.165 and 14.974 N, at the model\'s +10 and -10 mm rim boundaries. Both belts are inactive. Actual speed stays below 1 mm/s while desired speed exceeds 10 mm/s from 28.115 to 38.400 s; it then escapes. The observer sees both loaded shells accurately: equivalent-point error 0.195 mm. The HUD shows only the dominant shell B. Motor torques are nonzero and unsaturated.'),
            ('3 and 4. Straight, 20.80 and 22.40 s: several different situations.',
             'At 20.80 s all three phases are supported by shell B, including the panels with nonzero belt commands. At 22.40 s, -1 and +0.3 are still on shell B; +0.9 really is on belt B, carrying 18.190 N. In that +0.9 frame, signed cross-track error is +47.0 mm and sideways velocity is -34.2 mm/s: it is moving back toward the line. Sideways motion can be recovery as well as departure.')], 1)
        textpage(pdf, 'What explains the motion, and what remains open', [
            ('The straight -1 burst has stronger prior causal evidence.',
             'Its initiating reference burst is exactly shared with the earlier I-77 case: seven rows exceed 20 rad/s at 20.430-20.585 s. At 20.585 s the requested shaft/shell rates are about +26.06/-91.90 rad/s, with rolling-map condition number 571.82. Correct shell identity and only 0.140 mm point error rule out a large contact-position error at that sample. In the old 0.30 m/s experiment, limiting the entire short reference window sharply reduced the later departure. That establishes a contribution in the old trial; the current 0.60 m/s later response is not a fresh causal intervention.'),
            ('Measured shell motion fits the apparent sideways rolling.',
             'A separate model-kinematics check decomposes velocity at each physical pressure point into root translation, root tilt/spin and measured joint rotation. At straight 20.80 s, all three shell B point horizontal speeds are below 0.5 mm/s even while the wheel centre moves sideways. At eight 103.90 s, large measured shell-rotation terms oppose most of the large root lateral velocities. These identities support rolling through shell geometry as the immediate kinematic description. They do not assign the acceleration to an independent motor torque, lean change or ground force.'),
            ('The gap is a genuine multi-contact example, not a proven permanent jam.',
             'Its averaged XY rolling map is well conditioned (about 1.16), but separate full-3D constraints matter. At 35.40 s the native reference implies opposite vertical point velocities, +1.891/-1.521 mm/s, at the two rims. With zero reference body angular velocity, even the best joint-rate fit retains a 2.405 mm/s combined residual. This suggests incompatible contact requirements merit attention. It does not explain the entire ten-second stall or exclude escape by body rotation, support transfer or slip.'),
            ('Subsequent belt feedback and estimation disagreement are real.',
             'During the late-eight shell/belt switching, LQR belt requests reach about 1.8 m/s and clip to 0.6 m/s; rolling feedforward is small. The +0.3 inferred belt onset is 103.210 s versus physical belt pressure at 103.220 s, so the disagreement is not consistently a late estimate. Computation delay is not established. The logs support a coupled balance/contact-mode/saturation event, not one isolated belt fault.'),
            ('Evidence limits and decision.',
             'This audit uses saved 5 ms state rows, last-physics-solve pressure by family and aggregate ground wrench. Individual contact normals, vector forces and complete 1 ms force histories are unavailable for these cases. Source/data hashes, preceding-input timing and command identities were verified; private MuJoCo calls were kinematics only. No Gazebo run, controller change or new acceptance gate was added. Keep the baseline and the I-91 acceptance failures; distinguish the gap stall, reference burst and late-eight balance/contact transition.')], 2)
        textpage(pdf, 'The three straight starts need different explanations', [
            ('-1.0 rad: a bad rolling reference triggers a large feedback request.',
             'At 20.585 s, the joint-velocity error block alone requests +5.473 Nm on the shaft and -7.324 Nm on shell B. The total requests +4.741/-7.190 Nm clip to +1.5/-0.6 Nm. This follows near-parallel rolling directions, not a large contact-point error. Current and old state/reference/pressure histories are identical through 20.995 s, although emitted belt commands first differ at 20.685 s. The earlier I-77 reference-window intervention remains the strongest causal evidence for this initiating event. The present departure peaks at 151.014 mm at 22.575 s.'),
            ('+0.3 rad: the supplied frames show recovery from an earlier event.',
             'At 18.940 s the rolling-map condition is 822.12, with shaft/shell-B references +5.680/-18.306 rad/s. The shell-B request -1.283 Nm clips to -0.6 Nm. Later shell/belt switching accompanies outward speed up to 179.9 mm/s at 19.730 s. Departure peaks at 124.601 mm at 20.560 s. At both supplied frames, cross-track velocity reduces the departure. No intervention here separates the earlier reference spike from the later transfer dynamics. Old 0.30 and current 0.60 m/s recorded state histories are identical throughout this 45 s case despite some changed emitted belt commands.'),
            ('+0.9 rad: shell/body motion precedes the loaded-belt transfer.',
             'Across 16-25 s its rolling-map condition stays below 4.08 and raw joint references below 2.114 rad/s. At 20.470 s it moves outward at 129.7 mm/s while shell B is correctly assigned, both belt commands are zero and no actuator clips. Measured shell-B speed is 7.619 rad/s versus reference 1.688 rad/s. First recorded belt-B pressure in this window is 20.855 s, after departure begins. The exact prior force/torque cause remains open. Departure peaks at 59.718 mm at 21.830 s; loaded-belt motion at 22.400 s is bringing it back.'),
            ('Why the contact display alone can mislead.',
             'The HUD reports dominant inferred support, not the complete list of physical loaded patches. A belt can run in preparation without touching the ground; a second rim can carry significant load even when the HUD names only one shell. Current state must be paired with the previous held command. These distinctions explain why visual similarity need not imply the same failure mechanism.'),
            ('Presentation use and preserved evidence.',
             'Describe the baseline as a useful but phase-sensitive controller with specific unresolved limits. I-91 still has only one of nine cases passing every required motion/settling screen. This retrospective audit changes the explanation, not that score. Exact reports, source/data receipts, plots, kinematic identities and reproduction commands are indexed in docs/iterations/2026-11-28/video-event-audit/README.md. The earlier two-page narrative plus plots is retained as summary stage 01; this reading copy adds the completed phase-specific straight findings.')], 3)
        for title, relative in [
                ('Late-eight contact, motion and preceding input histories', 'eight_late/completed_stage01/late_eight_event.png'),
                ('The two-rim pause, pressure sharing and escape', 'gap/completed_stage01/gap_diagnostic.png'),
                ('Straight-path events in all three initial phases', 'straight/straight_event_timeline.png')]:
            fig = plt.figure(figsize=(11.69, 11.69), facecolor='white')
            ax = fig.add_axes([.02, .02, .96, .96])
            ax.imshow(plt.imread(HERE / relative)); ax.axis('off')
            pdf.savefig(fig); plt.close(fig)
        info = pdf.infodict()
        info['Title'] = 'I-92: four baseline video observations checked against recorded data'
        info['Subject'] = 'Retrospective simulator evidence, not controller modifications or force-level causal proof'
    write(out / 'artifact_manifest.json', {'files': {p.name: binding(p) for p in sorted(out.iterdir()) if p.is_file()}})
    print(out / 'I92-video-observations-verified.pdf')


if __name__ == '__main__':
    main()
