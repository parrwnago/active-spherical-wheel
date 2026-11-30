"""Descriptive actual spatial-section coverage; never loaded-feature proof."""
from pathlib import Path
import json
import numpy as np
import common as io

def write(signals, projection, route, definitions, out):
    static = json.loads((io.BASE/definitions['static_sections_relative']).read_text())
    progress = projection['progress']
    near = projection['distance_m'] <= .15
    times = signals['time_s']
    report = []
    for section in static:
        begin,end = section['distance_m']
        bins = np.linspace(begin,end,int(np.ceil((end-begin)/.05))+1)
        interior = near & (progress>=begin) & (progress<=end)
        occupied = np.unique(np.clip(np.searchsorted(bins,progress[interior],side='right')-1,0,len(bins)-2))
        entry = np.flatnonzero(interior)
        boundary = np.flatnonzero(near & (progress>=end-.025) & (progress<=end+.15))
        row = dict(section,observed_corridor_samples=int(interior.sum()),
                   first_near_section_time_s=float(times[entry[0]]) if len(entry) else None,
                   last_near_section_time_s=float(times[entry[-1]]) if len(entry) else None,
                   five_cm_spatial_bin_count=len(bins)-1, observed_five_cm_bins=len(occupied),
                   observed_five_cm_fraction=len(occupied)/(len(bins)-1),
                   recorded_near_section_end=bool(len(boundary)),
                   first_near_section_end_time_s=float(times[boundary[0]]) if len(boundary) else None)
        report.append(row)
    io.save(out/'sections.json',dict(iteration='I-114',sections=report,
        qualification='Static labels describe PLANNED terrain. Actual coverage uses exact nearest-reference-polyline projection of recorded robotXY within15cm, with5cm arc bins and near-section-end samples. This descriptive spatial evidence does not establish continuous/uninterrupted traversal, causal force, loadedrock/lava contact or contact success. Nonlocal nearestbranch ambiguity remains possible; timed reference/actualtrail stay visible.',
        nearest_candidate_certificate=projection['certificate'],
        candidate_segments_mean=float(np.mean(projection['candidate_count'])),
        candidate_segments_max=int(np.max(projection['candidate_count'])),
        full_route_five_cm_fraction=float(np.mean([x['observed_five_cm_fraction'] for x in report]))))
    np.savez_compressed(out/'section_projection.npz',time_s=times,nearest_arc_m=progress,distance_m=projection['distance_m'],nearest_segment=projection['segment'],within_15cm=near)
