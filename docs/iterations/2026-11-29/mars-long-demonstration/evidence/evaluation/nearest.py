"""Exact finite-polyline projection with certified KD-tree candidate pruning."""
import numpy as np
from scipy.spatial import cKDTree

def project(points, line, vertex_progress=None, chunk=1024):
    """Every excluded segment is farther than a known segment-distance upper bound.

    A segment midpoint is at most half its length from any of its points.
    Therefore the true nearest segment's midpoint lies within
    known_upper_distance + maximum_half_segment_length of the query. We query
    that complete ball, with outward floating tolerance, then compute exact
    clamped segment projections. KD-tree eps remains zero; no k-nearest shortcut.
    """
    points, line = np.asarray(points, float), np.asarray(line, float)
    original_edge = np.diff(line, axis=0)
    good = np.sum(original_edge*original_edge, axis=1) > 0
    original_ids = np.flatnonzero(good)
    if not len(original_ids):
        raise ValueError('At least one nonzero finite segment is required')
    a, edge = line[:-1][good], original_edge[good]
    edge2 = np.sum(edge*edge, axis=1)
    midpoint = a+edge/2
    tree = cKDTree(midpoint)
    half_max = float(np.sqrt(edge2).max()/2)
    n = len(points)
    distance = np.empty(n)
    segment = np.empty(n, dtype=np.int64)
    fraction = np.empty(n)
    candidate_count = np.empty(n, dtype=np.int64)
    for begin in range(0, n, chunk):
        p = points[begin:begin+chunk]
        _, initial = tree.query(p, k=1, eps=0, workers=1)
        delta = p-a[initial]
        along = np.clip(np.einsum('ni,ni->n', delta, edge[initial])/edge2[initial], 0, 1)
        upper = np.linalg.norm(delta-along[:,None]*edge[initial], axis=1)
        radius = np.nextafter(upper+half_max+1e-12, np.inf)
        candidates = tree.query_ball_point(p, radius, eps=0, workers=1, return_sorted=True)
        counts = np.fromiter(map(len,candidates), dtype=np.int64, count=len(p))
        if np.any(counts == 0):
            raise AssertionError('Certified ball unexpectedly lacks known upper-bound segment')
        offsets = np.r_[0,np.cumsum(counts)[:-1]]
        owner = np.repeat(np.arange(len(p)),counts)
        ids = np.concatenate(candidates)
        delta = p[owner]-a[ids]
        t = np.clip(np.einsum('ni,ni->n',delta,edge[ids])/edge2[ids],0,1)
        residual = delta-t[:,None]*edge[ids]
        squared = np.einsum('ni,ni->n',residual,residual)
        best = np.minimum.reduceat(squared,offsets)
        first_tie = np.where(squared == np.repeat(best,counts),np.arange(len(ids)),np.iinfo(np.int64).max)
        selected = np.minimum.reduceat(first_tie,offsets)
        out = slice(begin,begin+len(p))
        distance[out] = np.sqrt(best)
        segment[out] = original_ids[ids[selected]]
        fraction[out] = t[selected]
        candidate_count[out] = counts
    result = dict(distance_m=distance,segment=segment,fraction=fraction,
                  candidate_count=candidate_count,
                  certificate='Complete midpoint ball using exact known-segment upper bound + global maximum half-segment length + outward1e-12m tolerance; eps0. Exact clamped projections, no approximate nearest-k shortcut.')
    if vertex_progress is not None:
        progress = np.asarray(vertex_progress, float)
        result['progress'] = progress[segment]+fraction*(progress[segment+1]-progress[segment])
    return result
