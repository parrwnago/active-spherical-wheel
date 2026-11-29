"""I94 reading copy; descriptive figures/reports, never a new simulation."""
from pathlib import Path
from datetime import datetime, timezone
import hashlib
import json
import textwrap
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
BASE = HERE.parent


def binding(p): return {'bytes': p.stat().st_size, 'sha256': hashlib.sha256(p.read_bytes()).hexdigest()}


def write(p, value):
    with p.open('x') as f: json.dump(value, f, indent=2, allow_nan=False); f.write('\n')


def paragraph(fig, y, heading, body, width=99):
    fig.text(.075, y, heading, fontsize=11, weight='bold', va='top'); y -= .025
    lines = textwrap.wrap(body, width, break_long_words=False)
    fig.text(.075, y, '\n'.join(lines), fontsize=10, linespacing=1.4, va='top')
    return y - len(lines)*.0167 - .027


def page(title, number):
    fig = plt.figure(figsize=(8.27, 11.69), facecolor='white')
    fig.text(.075, .955, title, fontsize=17, weight='bold', va='top', color='#153b52')
    fig.text(.075, .916, 'I-94 | 28 November 2026 | Original eight, shaft +0.9 rad | B060 native LQR', fontsize=8.5, color='#555555')
    fig.text(.075, .03, f'One shortened causal pair, not a general controller fix or goal-settling test. | {number}', fontsize=8, color='#555555')
    return fig


def main():
    out = HERE / 'findings_stage01'; out.mkdir(exist_ok=False)
    inputs = [HERE/'completed_stage01/report.json', BASE/'verification/completed_stage01/report.json',
              BASE/'verification/comparison_stage01/report.json', HERE/'completed_stage01/gap_hold_comparison.png']
    write(out/'registered_before_reports.json', {'utc': datetime.now(timezone.utc).isoformat(),
        'scope': 'Reading copy after closed primary/independent reductions; no new numerical gate.',
        'source': {str(Path(__file__).relative_to(ROOT)): binding(Path(__file__))},
        'inputs': {str(p.relative_to(ROOT)): binding(p) for p in inputs}})
    r = json.loads(inputs[0].read_text()); assert all(r['native_all79_parity'].values())
    match = json.loads(inputs[2].read_text()); assert match['scalar_comparisons'] == 115
    arms = r['arms']; n = arms['native']; c = arms['release_moving_hold']
    def maximum(a, w, key, factor=1): return factor*a['windows'][w][key]['maximum']
    def endpoint(a, at, key, factor=1): return factor*min(a['snapshots'], key=lambda x: abs(x['time_s']-at))['signals'][key]
    table = [
        ['Low-motion sampled span', f"{n['low_motion_spans'][0]['continuous_grid_span_s']:.3f} s", f"{c['low_motion_spans'][0]['continuous_grid_span_s']:.3f} s"],
        ['25-40 s peak path distance', f"{maximum(n,'intervention','geometric_error_m',1000):.2f} mm", f"{maximum(c,'intervention','geometric_error_m',1000):.2f} mm"],
        ['25-40 s peak timed error', f"{maximum(n,'intervention','timed_error_m',1000):.2f} mm", f"{maximum(c,'intervention','timed_error_m',1000):.2f} mm"],
        ['0-45 s peak absolute tilt', f"{maximum(n,'whole_prefix','absolute_tilt_deg'):.2f} deg", f"{maximum(c,'whole_prefix','absolute_tilt_deg'):.2f} deg"],
        ['0-45 s peak 50 ms acceleration', f"{maximum(n,'whole_prefix','acceleration_50ms_3d_m_s2'):.3f} m/s2", f"{maximum(c,'whole_prefix','acceleration_50ms_3d_m_s2'):.3f} m/s2"],
        ['0-45 s peak total angular speed', f"{maximum(n,'whole_prefix','total_angular_speed_rad_s',180/3.141592653589793):.2f} deg/s", f"{maximum(c,'whole_prefix','total_angular_speed_rad_s',180/3.141592653589793):.2f} deg/s"],
        ['Clipped-command exposure', f"{n['commands']['own']['clipped_any_seconds']:.3f} s", f"{c['commands']['own']['clipped_any_seconds']:.3f} s"],
        ['45 s timed error', f"{endpoint(n,45,'timed_error_m',1000):.2f} mm", f"{endpoint(c,45,'timed_error_m',1000):.2f} mm"]]
    with PdfPages(out/'I94-gap-hold-findings.pdf') as pdf:
        fig = page('A specific hold rule prolongs the gap pause', 1)
        y = paragraph(fig,.875,'What was changed',
            'Compare unchanged native control with suppression of only the axial normal hold while requested speed exceeds 0.01 m/s and native two-rim hold is active, within physical 25-40 s. Keep the 0.2 s rim filter, LQR, momentum observer, feedforward, preview, reference and actuator limits. Both runs stop physically at 45 s on the original 133 s route.')
        ax = fig.add_axes([.075,.365,.85,.32]); ax.axis('off')
        tab = ax.table(cellText=table, colLabels=['Measure / window', 'Native', 'Release moving hold'], colWidths=[.52,.23,.25], loc='center', cellLoc='left')
        tab.auto_set_font_size(False); tab.set_fontsize(8.4); tab.scale(1,1.65)
        for (row,col), cell in tab.get_celld().items():
            cell.set_edgecolor('#d0d8dd')
            if row==0: cell.set_facecolor('#153b52'); cell.set_text_props(color='white',weight='bold')
        y = paragraph(fig,.32,'What the result establishes',
            'The native pause lasts 28.115-38.400 s; the treated span ends at 29.270 s. The rule causally contributes to the long pause in this case. The first command changes at 27.905 s, with physical state first changing at 27.910 s. This is not a new sensor effect. Both runs complete without a reported fall, and native reproduces all 79 original I-91 fields through 45 s apart from the declared final held-mask shortening.')
        y = paragraph(fig,y,'Why it is not ready for adoption',
            'The robot travels sooner but leans more and develops sharper later motion, new shell-B clipping and a worse 45 s timed error. Candidate error to its own desired-up target cannot be treated as unchanged balance performance: its error to the saved native target reaches 9.055 degrees. No full-route, goal-arrival or rotation-settling claim follows.')
        assert y>.05; pdf.savefig(fig); fig.savefig(out/'page_1.png',dpi=120); plt.close(fig)
        fig = page('Preserve rest stability; plan deliberate gap exit', 2)
        y = .875
        for heading, body in [
            ('The rule has a valid purpose at rest.',
             'Two loaded rims form a stable base. Their load split changes the wrench-equivalent support direction even on unchanged terrain. Following that axial direction can create positive feedback and tip the wheel toward the more loaded rim, so native control holds it at low speed. The same rule also acts when a trajectory requests travel. Releasing it demonstrates an effect on locomotion; it does not prove that the released normal is a more accurate terrain estimate.'),
            ('Both contacts were already represented.',
             'The support locator creates two rim records and the native rolling calculation stacks separate XY constraints. I-92\'s mean-map condition was a diagnostic, not the complete solve. Current reference/gain design lacks a demonstrated deliberate support-transfer maneuver for escaping this stable gap configuration.'),
            ('The physical trace rules out belt forces in the middle of this pause.',
             'The new 1 ms record contains only admitted shell contacts throughout the fixed 30-38 s interval, with no belt or body contact rows. At 35.4 s shell pressures are 3.165/14.974 N and native hold is active. All admitted force vectors were retained, including zero-pressure tangential rows. Such rows do occur at the earlier 28.115 s entry sample, so the fixed-window finding must not be generalized to every instant.'),
            ('The 40 s boundary did not directly flip the hold.',
             'Both arms already have hold false at 39.995, 40.000 and 40.005 s. The candidate angular peak at 41.305 s and acceleration peak at 42.040 s must not automatically be blamed on a discontinuous 40 s restoration. They reflect differing later states and control/contact histories. The original 27-42 s video selection is retained; a separately labelled posthoc extension shows the later regression through 45 s.'),
            ('Next design direction, proposed rather than implemented.',
             'Keep the estimator\'s protection against ambiguous rim normals. When travel is requested but the wheel remains nearly stationary on both rims, explicitly request a bounded posture/load transfer to release one rim, then blend back to normal tracking. Register the direction, amplitude, rate and limits before a new comparison. Test configuration-based activation across all starting phases and the complete route including the goal hold. Do not treat a time-gated estimator release as the finished controller.'),
            ('Evidence checks and scope.',
             'Two actual exit-0 physical runs, each 45 s and 9,001 states, each with 12,500 captured 1 ms solves. Ten selected runner and four arithmetic/timing contracts passed; these are not extra physical trials or a full-repository suite. Independent shared-metric comparison agrees on 115 quantities within 2.66e-12. Production/default files remain unchanged. The separate late-eight departure and reference-singularity problem are not solved by this probe.')]:
            y = paragraph(fig,y,heading,body)
        assert y>.05; pdf.savefig(fig); fig.savefig(out/'page_2.png',dpi=120); plt.close(fig)
        fig = plt.figure(figsize=(10,13),facecolor='white'); ax=fig.add_axes([.01,.01,.98,.98]); ax.imshow(plt.imread(inputs[3])); ax.axis('off'); pdf.savefig(fig); plt.close(fig)
        pdf.infodict()['Title']='I-94 gap hold: causal improvement with retained regressions'
    write(out/'artifact_manifest.json', {'files': {p.name:binding(p) for p in sorted(out.iterdir()) if p.is_file()}})
    print(out/'I94-gap-hold-findings.pdf')


if __name__=='__main__': main()
