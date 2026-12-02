#!/usr/bin/env python3
"""I-117: independently reduce and plot declared finite-time recovery trials.

This script never advances a simulator. It marks sampled initial conditions,
including missing/invalid results, without interpolating an attraction boundary.
"""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.backends.backend_pdf import PdfPages
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
LIMITS = {"tilt_deg": .5, "goal_distance_m": .02,
          "xy_speed_m_s": .02, "angular_speed_rad_s": .05}
SUPPORTS = ("shell_A", "shell_B", "belt_A", "belt_B")
STYLES = {
    "settled": ("#087d8d", "s", "Settled"),
    "upright_unsettled": ("#e3a83e", "s", "Upright, unsettled"),
    "fallen": ("#b52b4a", "X", "Fallen"),
    "invalid_incomplete": ("#282f3b", "x", "Invalid / incomplete"),
    "pending": ("#7a8796", "D", "Pending / unresolved"),
    "not_run": ("#c2cbd2", ".", "Not run"),
}


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def binding(path):
    path = Path(path).resolve()
    return {"path": str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path),
            "bytes": path.stat().st_size, "sha256": digest(path)}


def dump(path, obj):
    Path(path).write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")


def validate_rate_overlay(base, rate, base_cases):
    """Allow a declared validator-only revision, never silently mix controllers."""
    old=json.loads((base/'protocol.json').read_text())
    new=json.loads((rate/'protocol.json').read_text())
    new_manifest=json.loads((rate/'cases.json').read_text())
    new_cases={c['case_id']:c for c in new_manifest['cases']}
    old_cases={c['case_id']:c for c in base_cases}
    if old_cases!=new_cases:
        raise ValueError('Rate overlay changes the declared initial conditions or grid')
    immutable=('ground','simulator','controller_parameters','control_dt_s','physics_dt_s',
               'horizon_s','final_window_s','limits','strict_less_than','design_bounds',
               'operating_bounds','anchor_phase_rad','anchor_policy','nominal_joint_policy',
               'initial_orientation','initial_rate_frame','reset_policy','failure_policy',
               'nominal_supports','configuration','inputs','plugin_bindings')
    for key in immutable:
        if old[key]!=new[key]:raise ValueError(f'Rate overlay changes scientific condition: {key}')
    old_sources={r['path']:r['sha256'] for r in old['source_bindings']}
    new_sources={r['path']:r['sha256'] for r in new['source_bindings']}
    changed_sources=[k for k in old_sources.keys()|new_sources.keys() if old_sources.get(k)!=new_sources.get(k)]
    if changed_sources!=['scripts/run-recovery-region.py']:
        raise ValueError(f'Unexpected rate source changes: {changed_sources}')
    differences={k:{'original':old.get(k),'rate_revision':new.get(k)}
                 for k in old.keys()|new.keys() if old.get(k)!=new.get(k) and k!='source_bindings'}
    # Case equality covers nominal initial qpos/qvel, geometry and selected views.
    return {'status':'pass','scope':'Same declared physics, controller, grid and requested initial states; only runner source may change and requires separate validator-only code review.',
            'all_case_initial_conditions_exactly_equal':True,'immutable_protocol_keys_checked':list(immutable),
            'changed_source_paths':changed_sources,'other_protocol_differences':differences,
            'original_protocol':binding(base/'protocol.json'),'rate_protocol':binding(rate/'protocol.json'),
            'rate_manifest':binding(rate/'cases.json')}


def reduce_record(case, summary, raw):
    """Compute the fixed final-2-second criteria from physical state arrays."""
    t, q, v = (np.asarray(raw[k]) for k in ("time_s", "qpos", "qvel"))
    fall = np.asarray(raw["balance_failed"], bool)
    horizon = float(summary.get("horizon_s", summary.get("requested_horizon_s", 10.)))
    if t.ndim != 1 or len(t) < 2 or q.shape != (len(t), 10) or v.shape != (len(t), 9):
        raise ValueError("State arrays do not match time/qpos10/qvel9 contract")
    if fall.shape != t.shape or not np.all(np.isfinite(np.r_[t, q.ravel(), v.ravel()])):
        raise ValueError("Invalid fall shape or nonfinite state")
    if not np.all(np.diff(t) > 0):
        raise ValueError("Nonmonotone physical clock")
    if float(np.max(abs(np.diff(t) - .005))) > 1e-8:
        raise ValueError("Recorded time is not contiguous at the declared 5 ms period")
    quat = q[:, 3:7]
    norms = np.linalg.norm(quat, axis=1)
    if np.max(abs(norms - 1.)) > 1e-6:
        raise ValueError("Physical quaternions are not unit length")
    # Independent of logger's MuJoCo rotation helper; q = (w,x,y,z).
    up_z = 1. - 2. * (quat[:, 1] ** 2 + quat[:, 2] ** 2)
    tilt = np.rad2deg(np.arccos(np.clip(up_z, -1., 1.)))
    xy_ref = np.asarray(summary.get("reference_xy_m", [0., 0.]))
    values = {"tilt_deg": tilt, "goal_distance_m": np.linalg.norm(q[:, :2] - xy_ref, axis=1),
              "xy_speed_m_s": np.linalg.norm(v[:, :2], axis=1),
              "angular_speed_rad_s": np.linalg.norm(v[:, 3:6], axis=1)}
    if "reference_xy" in raw:
        ref = np.asarray(raw["reference_xy"])
        if not np.allclose(ref, xy_ref, rtol=0, atol=1e-12):
            raise ValueError("Stationary reference differs from declared goal")
    if "tilt_rad" in raw:
        # Near zero arccos is sensitive to tiny matrix/quaternion differences.
        if np.max(abs(tilt - np.rad2deg(raw["tilt_rad"]))) > 3e-5:
            raise ValueError("Logged tilt and quaternion-derived tilt disagree")
    complete = bool(abs(t[-1] - horizon) <= 1e-8 and abs(t[0]) <= 1e-8)
    mask = t >= horizon - 2. - 1e-9
    has_window = complete and int(mask.sum()) == 401
    metrics = {key: float(np.max(x[mask])) if has_window else None for key, x in values.items()}
    criteria = {key: metrics[key] is not None and metrics[key] < bound for key, bound in LIMITS.items()}
    contact_failed = bool(np.any(fall))
    excessive_tilt = tilt > 70.
    failed = bool(contact_failed or np.any(excessive_tilt))
    summary_outcome = summary.get("classification", summary.get("outcome", summary.get("status")))
    if summary_outcome == "invalid_incomplete":
        outcome = "invalid_incomplete"
    elif failed:
        outcome = "fallen"
    elif not complete:
        outcome = "invalid_incomplete"
    elif all(criteria.values()):
        outcome = "settled"
    else:
        outcome = "upright_unsettled"
    each_ok = np.logical_and.reduce([values[k] < LIMITS[k] for k in LIMITS])
    suffix = np.logical_and.accumulate(each_ok[::-1])[::-1]
    sustained = float(t[np.flatnonzero(suffix)[0]]) if outcome == "settled" else None
    independent = {
        "outcome": outcome, "completed_horizon": complete, "physical_end_s": float(t[-1]),
        "rows": len(t), "final_window_rows": int(mask.sum()) if has_window else 0,
        "final_window_metrics": metrics, "criteria": criteria,
        "failed_criteria": [key for key, passed in criteria.items() if not passed],
        "peak_tilt_deg": float(max(tilt)), "peak_goal_distance_m": float(max(values["goal_distance_m"])),
        "fall_time_s": float(t[np.flatnonzero(fall | excessive_tilt)[0]]) if failed else None,
        "physical_body_contact_detected": contact_failed,
        "tilt_70deg_stop_reached": bool(np.any(excessive_tilt)),
        "sustained_through_end_start_s": sustained,
        "summary_outcome": summary_outcome,
        "summary_outcome_matches": summary_outcome == outcome,
        "logger_tilt_max_difference_deg": float(np.max(abs(tilt-np.rad2deg(raw["tilt_rad"])))) if "tilt_rad" in raw else None,
        "final_window_joint_speed_max_abs_rad_s": np.max(abs(v[mask,6:9]),axis=0).tolist() if has_window else None,
        "joint_speed_note":"Shaft, shell A, shell B; reported separately, not added to the frozen body/task settling criteria.",
    }
    logged_metrics = summary.get("final_window_metrics", summary.get("final_window_maxima", {}))
    independent["summary_metric_differences"] = {
        key: float(metrics[key] - logged_metrics[key])
        for key in metrics if metrics[key] is not None and logged_metrics.get(key) is not None}
    if "applied" in raw and "input_bounds" in raw:
        u, bounds = np.asarray(raw["applied"]), np.asarray(raw["input_bounds"])
        held = np.asarray(raw.get("command_held_after_row", np.r_[np.ones(len(t)-1, bool), False]), bool)
        if u.shape != (len(t), 5) or np.any(bounds <= 0):
            raise ValueError("Bad actuator log/bounds shape")
        normalized = abs(u) / bounds
        independent["largest_normalized_applied_input"] = float(np.max(normalized[held])) if held.any() else None
        independent["limit_time_s_by_input"] = (np.sum(normalized[held] >= 1.-1e-8, axis=0)*.005).tolist()
        if np.max(normalized[held]) > 1. + 1e-8:
            raise ValueError("Applied command exceeds declared bounds")
    return independent


def grid_view(row, view):
    case = row["case"]
    if view == "tilt":
        return abs(float(case.get("roll_rate_deg_s", 0))) < 1e-12
    return case["support"] in ("shell_A", "belt_A") and abs(float(case["pitch_deg"])) < 1e-12


def centered_discrete_box(rows, support):
    selected = [r for r in rows if r["case"]["support"] == support and grid_view(r, "tilt")]
    lookup = {(float(r["case"]["roll_deg"]), float(r["case"]["pitch_deg"])): r["outcome"] for r in selected}
    if lookup.get((0., 0.)) != "settled":
        return None
    widths = sorted(set(abs(v) for key in lookup for v in key))
    best = 0.
    for width in widths:
        ticks = [x for x in sorted(set(k[0] for k in lookup)) if abs(x) <= width]
        if all(lookup.get((x, y)) == "settled" for x in ticks for y in ticks):
            best = width
        else:
            break
    return best


def render_view(rows, view, title_note):
    supports = SUPPORTS if view == "tilt" else ("shell_A", "belt_A")
    fig, axes = plt.subplots(2 if view == "tilt" else 1, 2,
                             figsize=(8.1, 8.2 if view == "tilt" else 4.9), squeeze=False)
    plt.rcParams.update({"svg.fonttype": "none", "pdf.fonttype": 42})
    for ax, support in zip(axes.flat, supports):
        panel = [r for r in rows if r["case"]["support"] == support and grid_view(r, view)]
        for outcome, (color, marker, _) in STYLES.items():
            chosen = [r["case"] for r in panel if r["outcome"] == outcome]
            ax.scatter([x["roll_deg"] for x in chosen],
                       [x["pitch_deg"] if view == "tilt" else x["roll_rate_deg_s"] for x in chosen],
                       s=83 if outcome != "not_run" else 21, c=color, marker=marker,
                       linewidths=1.4, zorder=4)
        ax.set_xlim(-9, 9)
        ax.set_xticks(np.arange(-8, 9, 2))
        ax.set_xlabel("Initial roll offset (deg)")
        ax.set_ylim((-9, 9) if view == "tilt" else (-45, 45))
        ax.set_yticks(np.arange(-8, 9, 2) if view == "tilt" else np.arange(-40, 41, 10))
        ax.set_ylabel("Initial pitch offset (deg)" if view == "tilt" else "Initial body roll rate (deg/s)")
        ax.grid(alpha=.15)
        counts = Counter(r["outcome"] for r in panel)
        valid_count=sum(counts[k] for k in ('settled','upright_unsettled','fallen'))
        phase=panel[0]['case']['nominal_phase_rad'] if panel else float('nan')
        statusline=f"{counts['settled']}/{valid_count} valid starts settled" if valid_count else 'No valid starts yet'
        for key,label in (('invalid_incomplete','invalid'),('pending','pending'),('not_run','not run')):
            if counts[key]:statusline+=f"; {counts[key]} {label}"
        ax.set_title(support.replace("_", " ")+f", shaft {phase:+.2f} rad\n"+statusline,fontsize=10)
        nominal = next((r for r in panel if all(abs(r['case'].get(k,0))<1e-12 for k in ('roll_deg','pitch_deg','roll_rate_deg_s'))), None)
        if nominal and nominal["outcome"] != "settled":
            ax.text(.5, 1.01, "Nominal hold: " + STYLES[nominal['outcome']][2].lower(),
                    color="#b52b4a", ha="center", transform=ax.transAxes, fontsize=8)
        ax.set_axisbelow(True)
    shown_outcomes={r['outcome'] for r in rows if grid_view(r,view) and r['case']['support'] in supports}
    handles = [Line2D([], [], marker=m, color=c, linestyle="", markersize=7, label=label)
               for outcome,(c, m, label) in STYLES.items() if outcome in shown_outcomes]
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(.5, .060), ncol=3, frameon=False, fontsize=9)
    fig.suptitle("Empirical recovery map: 10 s, flat ground", fontsize=15, y=.985)
    fig.text(.5, .94 if view == "tilt" else .91, title_note, ha="center", fontsize=9)
    start_note=('Requested start: all initial velocities zero' if view=='tilt' else
                'Requested start: pitch offset = 0°; all velocities except body roll rate are zero')
    fig.text(.5,.908 if view=='tilt' else .855,start_note,ha='center',fontsize=9)
    fig.text(.5, .018, "Gazebo/DART, g = 9.81 m/s²; native N, 0.6 m/s belts. Sampled starts; no certified boundary.",
             ha="center", fontsize=9)
    fig.tight_layout(rect=[.02, .14 if view == "tilt" else .21, .99, .92 if view == "tilt" else .88])
    return fig


def representative_traces(rows, campaign, out):
    """A deterministic posthoc illustration, never an added causal comparison."""
    candidates = [r for r in rows if r['case']['support']=='shell_A' and grid_view(r,'tilt')]
    unsettled = [r for r in candidates if r['outcome']=='upright_unsettled']
    settled = [r for r in candidates if r['outcome']=='settled' and
               abs(r['case']['roll_deg'])+abs(r['case']['pitch_deg']) > 0]
    norm2 = lambda r: r['case']['roll_deg']**2+r['case']['pitch_deg']**2
    selection = {"status":"not_available", "posthoc":True,
        "rule":"Shell A tilt slice: select upright-unsettled start with smallest roll²+pitch², then case ID. Select nonzero settled start with nearest squared tilt magnitude, then nearest roll/pitch coordinates, then case ID.",
        "scope":"Illustration selected after outcomes; same existing episodes, no additional trial or paired causal estimate."}
    if not unsettled or not settled:
        selection['reason']='Needs at least one upright-unsettled and one nonzero settled shell-A tilt start.'
        dump(out/'representative_selection.json',selection)
        return selection
    u=min(unsettled,key=lambda r:(norm2(r),r['case']['case_id']))
    s=min(settled,key=lambda r:(abs(norm2(r)-norm2(u)),
                              (r['case']['roll_deg']-u['case']['roll_deg'])**2+
                              (r['case']['pitch_deg']-u['case']['pitch_deg'])**2,
                              r['case']['case_id']))
    selection.update(status='selected', cases=[r['case'] for r in (s,u)],
                     outcomes=[r['outcome'] for r in (s,u)])
    fig,axes=plt.subplots(2,2,figsize=(8.1,5.7),sharex=True)
    labels=[('Tilt from upright (deg)',.5),('Goal distance (mm)',20.),
            ('XY speed (mm/s)',20.),('Angular speed (rad/s)',.05)]
    for row,color in ((s,STYLES['settled'][0]),(u,STYLES['upright_unsettled'][0])):
        case=row['case'];path=campaign/'cases'/case['case_id']/'rollout.npz'
        with np.load(path,allow_pickle=False) as raw:
            t=raw['time_s'];q=raw['qpos'];v=raw['qvel']
            tilt=np.rad2deg(np.arccos(np.clip(1.-2.*(q[:,4]**2+q[:,5]**2),-1.,1.)))
            values=(tilt,1000*np.linalg.norm(q[:,:2],axis=1),1000*np.linalg.norm(v[:,:2],axis=1),np.linalg.norm(v[:,3:6],axis=1))
            label=f"{STYLES[row['outcome']][2]}: roll {case['roll_deg']:+g}°, pitch {case['pitch_deg']:+g}°"
            for ax,signal in zip(axes.flat,values):ax.plot(t,signal,lw=1.2,color=color,label=label)
    for ax,(label,limit) in zip(axes.flat,labels):
        ax.axhspan(0,limit,color='#edf4f1',zorder=0)
        ax.axhline(limit,color='#b52b4a',ls='--',lw=1.)
        ax.axvspan(8,10,color='#53687a',alpha=.07,zorder=0)
        ax.set_ylabel(label);ax.set_xlim(0,10);ax.set_ylim(bottom=0);ax.grid(alpha=.15)
    for ax in axes[-1]:ax.set_xlabel('Time since release (s)')
    fig.suptitle('Shell A recoveries (shaft +0.30 rad): selected after outcomes',fontsize=13,y=.99)
    handles,legendlabels=axes.flat[0].get_legend_handles_labels()
    fig.legend(handles,legendlabels,loc='upper center',bbox_to_anchor=(.5,.94),ncol=1,frameon=False,fontsize=9)
    fig.text(.5,.018,'Flat ground, g = 9.81 m/s². Dashed: settling limits; shaded: final 2 s. Two starts from the same map.',ha='center',fontsize=9)
    fig.tight_layout(rect=[.01,.05,.99,.84])
    for ext in ('pdf','svg','png'):fig.savefig(out/f'representative_recovery_traces.{ext}',dpi=220)
    plt.close(fig)
    dump(out/'representative_selection.json',selection)
    return selection


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", type=Path, required=True)
    parser.add_argument("--rate-campaign", type=Path,
                        help="Explicit validator-revision campaign for nonzero-rate starts only; zero-rate starts stay in the original campaign.")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.campaign=args.campaign.resolve()
    if args.rate_campaign:args.rate_campaign=args.rate_campaign.resolve()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(__file__, out / "executed_analyze-recovery-region.py")
    manifest_path = args.campaign.resolve()/"cases.json"
    manifest = json.loads(manifest_path.read_text())
    protocol=json.loads((args.campaign/'protocol.json').read_text())
    if protocol['limits']!=LIMITS or protocol['horizon_s']!=10. or protocol['control_dt_s']!=.005:
        raise ValueError('This reducer requires the frozen I-117 limits,10s horizon and5ms control interval')
    if protocol['configuration']['simulation']['gravity_m_s2']!=[0.,0.,-9.81]:
        raise ValueError('The publication gravity label requires the declared Earth-gravity model')
    cases = manifest["cases"]
    try:
        overlay=validate_rate_overlay(args.campaign,args.rate_campaign,cases) if args.rate_campaign else None
    except (ValueError,KeyError) as exc:
        dump(out/'analysis_error.json',{'status':'failed_before_reduction','error':f'{type(exc).__name__}: {exc}',
                                       'source':binding(__file__)})
        raise
    if overlay:dump(out/'rate_overlay_validation.json',overlay)
    if len({c["case_id"] for c in cases}) != len(cases):
        raise ValueError("Duplicate case IDs would double count episodes")
    unique_starts = [(c["support"], c["roll_deg"], c["pitch_deg"], c["roll_rate_deg_s"]) for c in cases]
    if len(set(unique_starts)) != len(cases):
        raise ValueError("Overlapping physical starts must reuse an episode")
    shutil.copyfile(manifest_path, out / "campaign_cases.json")
    dump(out/"registered_before_analysis.json", {"iteration":"I-117", "source":binding(__file__),
         "campaign_manifest":binding(manifest_path), "criteria":LIMITS,
         "rate_overlay":overlay,
         "final_window_s":[8.,10.], "scope":"State reduction and plots only; zero simulator advancement."})
    rows, input_bindings = [], [binding(manifest_path),binding(args.campaign/'protocol.json')]
    campaigns={'original':args.campaign}
    if args.rate_campaign:
        campaigns['rate_revision']=args.rate_campaign
        input_bindings.extend([binding(args.rate_campaign/'cases.json'),binding(args.rate_campaign/'protocol.json')])
    exits={}
    for label,campaign in campaigns.items():
        exits[label]={}
        for path in sorted(campaign.glob('batch*/*.exit.json')):
            record=json.loads(path.read_text())
            exits[label].setdefault(record['case_id'],[]).append({'record':record,'binding':binding(path)})
            input_bindings.append(binding(path))
    setup_history=[]
    for case in cases:
        label='rate_revision' if args.rate_campaign and case['roll_rate_deg_s']!=0 else 'original'
        folder = campaigns[label]/"cases"/case["case_id"]
        if label=='rate_revision':
            previous=args.campaign/'cases'/case['case_id']
            if previous.exists():
                error=previous/'error.json'
                if not error.exists() or any((previous/n).exists() for n in ('summary.json','rollout.npz','partial_rollout.npz')):
                    raise ValueError(f'Rate overlay would supersede an unresolved or physical original attempt: {case["case_id"]}')
                error_record=json.loads(error.read_text())
                if error_record.get('partial_rows',0)!=0:raise ValueError('Rate overlay may replace pre-control setup attempts only')
                previous_error=binding(error);input_bindings.append(previous_error)
                setup_history.append({'case_id':case['case_id'],'original_error':previous_error,
                                      'original_worker_exits':[r['record'] for r in exits['original'].get(case['case_id'],[])],
                                      'partial_rows':0,'outcome':'invalid_incomplete',
                                      'selected_later_campaign':str(args.rate_campaign),
                                      'note':'Earlier failed release-validation attempt retained separately; no controlled state history was recorded.'})
        summary_path, raw_path = folder/"summary.json", folder/"rollout.npz"
        error_path = folder/"error.json"
        row = {"case":case,"outcome":"not_run","selected_campaign":label,
               "initialized_before_control_record_exists":(folder/'initialized_before_control.json').exists()}
        exit_records=exits[label].get(case['case_id'],[])
        if exit_records:row['worker_exits']=[r['record'] for r in exit_records]
        if error_path.exists():
            error=json.loads(error_path.read_text())
            input_bindings.append(binding(error_path))
            row.update(outcome="invalid_incomplete", setup_or_worker_error=error,
                       analysis_issue="Recorded worker exception; not classified as a controller fall")
            partial=folder/"partial_rollout.npz"
            if partial.exists(): input_bindings.append(binding(partial))
        elif summary_path.exists():
            summary=json.loads(summary_path.read_text())
            input_bindings.append(binding(summary_path))
            row["source_summary"]=str(summary_path)
            row["fall_reason"]=summary.get("fall_reason")
            row["initialization"]=summary.get("initialization")
            try:
                if not raw_path.exists():
                    raise ValueError("Summary exists but rollout.npz does not")
                input_bindings.append(binding(raw_path))
                with np.load(raw_path,allow_pickle=False) as data:
                    row.update(reduce_record(case,summary,{k:data[k] for k in data.files}))
            except (ValueError, KeyError, IndexError) as exc:
                row.update(outcome="invalid_incomplete", analysis_issue=f"{type(exc).__name__}: {exc}",
                           source_outcome=summary.get("classification",summary.get("outcome",summary.get("status"))))
        elif folder.exists() or exit_records:
            row.update(outcome="invalid_incomplete" if exit_records else "pending",
                       analysis_issue="A launch/setup directory exists without a completed summary; pending means no process completion/error record is available, not a failed physical trial.")
            row['initialized_before_control_record_exists']=(folder/'initialized_before_control.json').exists()
            for name in ('registered_before_setup.json','initialized_before_control.json'):
                if (folder/name).exists():input_bindings.append(binding(folder/name))
        if any(r['record'].get('returncode',0)!=0 for r in exit_records):
            row['outcome_before_worker_exit_check']=row['outcome']
            row.update(outcome='invalid_incomplete',worker_exit_issue='Nonzero worker process exit; original attempt remains invalid/incomplete.')
        rows.append(row)
    counts=Counter(r["outcome"] for r in rows)
    disagreements=[r["case"]["case_id"] for r in rows if r.get("summary_outcome_matches") is False]
    report={"iteration":"I-117","planned_unique_episodes":len(cases),
            "conditions":{"simulator":protocol['simulator'],"ground":protocol['ground'],
                          "gravity_m_s2":protocol['configuration']['simulation']['gravity_m_s2'],
                          "controller_parameters":protocol['controller_parameters'],
                          "design_bounds":protocol['design_bounds'],"operating_bounds":protocol['operating_bounds'],
                          "anchor_phase_rad":protocol['anchor_phase_rad']},
            "case_outcomes":dict(counts),"criteria":LIMITS,"final_window_s":[8.,10.],
            "counts_are_disjoint":True,"independent_summary_disagreements":disagreements,
            "scope":"Finite-time sample map of declared initial-condition slices; not a certified nonlinear region of attraction.",
            "input_bindings":input_bindings,"per_support":{},"cases":rows,
            "source_campaigns":{k:str(v) for k,v in campaigns.items()},
            "rate_overlay_validation":overlay,"earlier_precontrol_setup_attempts":setup_history,
            "attempt_count_note":"Selected unique-start outcomes exclude separately retained failed pre-control attempts. The original tilt failures are never replaced; any external isolated diagnostic repeat is outside this map."}
    report['observed_execution']={
        'completed_10s_horizons':sum(bool(r.get('completed_horizon')) for r in rows),
        'cases_with_confirmed_control_initialization':sum(r['initialized_before_control_record_exists'] for r in rows),
        'cases_with_reduced_physical_state_history':sum('rows' in r for r in rows),
        'invalid_requested_starts':counts['invalid_incomplete'],
        'pending_or_unresolved_workers':counts['pending'],
        'not_run_requested_starts':counts['not_run'],
        'note':'A setup/process failure without a released state history is not counted as a controlled physical episode.'}
    report["views"]={view:{"planned_grid_positions":sum(grid_view(r,view) for r in rows),
                            "outcomes":dict(Counter(r['outcome'] for r in rows if grid_view(r,view)))}
                     for view in ("tilt","rate")}
    report["overlapping_view_positions"]=sum(grid_view(r,"tilt") and grid_view(r,"rate") for r in rows)
    report["view_count_note"]="Tilt and rate views overlap at zero-rate starts; count physical episodes from the disjoint case_outcomes, not by adding figure counts."
    for support in SUPPORTS:
        group=[r for r in rows if r["case"]["support"]==support]
        tilt_group=[r for r in group if grid_view(r,'tilt')]
        valid_tilt=[r for r in tilt_group if r['outcome'] in ('settled','upright_unsettled','fallen')]
        observed_nonsettling=[r for r in valid_tilt if r['outcome']!='settled']
        if observed_nonsettling:
            boundary_note='Non-settling starts are observed within the grid; no smooth or certified boundary is inferred.'
        elif valid_tilt:
            boundary_note='No non-settling boundary observed among valid tested tilt starts. Missing/setup-failed grid points remain unknown; a smaller complete square caused by them is not a recovery limit.'
        else:
            boundary_note='No valid tested tilt starts are available.'
        failures=Counter(k for r in group if r['outcome']=='upright_unsettled' for k in r.get("failed_criteria",[]))
        report["per_support"][support]={"unique_case_outcomes":dict(Counter(r['outcome'] for r in group)),
            "tilt_view_outcomes":dict(Counter(r['outcome'] for r in tilt_group)),
            "valid_tested_tilt_starts":len(valid_tilt),
            "tilt_boundary_interpretation":boundary_note,
            "unsettled_gate_failure_counts":dict(failures),
            "largest_all_settled_tested_centered_tilt_square_halfwidth_deg":centered_discrete_box(rows,support),
            "square_qualification":"Grid samples only; no assertion about intervening or untested states."}
    report['representative_traces']=representative_traces(rows,args.campaign,out)
    dump(out/"report.json",report)
    columns=["case_id","support","roll_deg","pitch_deg","roll_rate_deg_s","outcome","physical_end_s",
             *LIMITS,"failed_criteria","fall_time_s","peak_tilt_deg","peak_goal_distance_m","sustained_through_end_start_s"]
    with (out/"case_metrics.csv").open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=columns);writer.writeheader()
        for row in rows:
            flat={k:row.get(k) for k in columns}
            flat.update({k:row['case'].get(k) for k in columns if k in row['case']})
            flat.update(row.get("final_window_metrics",{}))
            flat['failed_criteria']=";".join(row.get("failed_criteria",[]))
            writer.writerow(flat)
    title_note="Final 2 s: tilt < 0.5°, goal < 20 mm, XY speed < 20 mm/s, rotation < 0.05 rad/s"
    with PdfPages(out/"recovery_maps.pdf") as pdf:
        for view in ("tilt","rate"):
            if not any(grid_view(r,view) for r in rows):continue
            fig=render_view(rows,view,title_note)
            pdf.savefig(fig)
            for ext in ("png","svg","pdf"):
                fig.savefig(out/f"recovery_{view}.{ext}",dpi=220)
            plt.close(fig)
    dump(out/"artifact_manifest.json", {"iteration":"I-117","files":[binding(p) for p in sorted(out.iterdir()) if p.is_file()]})
    print(json.dumps({"output":str(out),"planned_unique_episodes":len(cases),"outcomes":dict(counts),
                      "summary_disagreements":disagreements}))


if __name__ == "__main__":
    main()
