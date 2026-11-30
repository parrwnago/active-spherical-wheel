"""Independent exact finite-segment distance using vertex upper-bound balls."""
import numpy as np
from scipy.spatial import cKDTree

def distances(points, line, chunk=512):
    """Prune only segments whose midpoints cannot contain a better projection.

    A nearest VERTEX distance is an upper bound on nearest-polyline distance.
    The nearest segment midpoint must lie within that upper bound plus the
    longest segment half-length. Exact ball search + perpendicular/end-clamp
    arithmetic independently implements the finite-polyline result.
    """
    points,line=np.asarray(points,float),np.asarray(line,float)
    a,b=line[:-1],line[1:]
    edge=b-a
    lengths=np.hypot(edge[:,0],edge[:,1])
    good=lengths>0
    a,b,edge,lengths=a[good],b[good],edge[good],lengths[good]
    if not len(a):raise ValueError('Nonzero finite segment required')
    vertices=cKDTree(line)
    segments=cKDTree((a+b)/2)
    max_half=float(max(lengths)/2)
    result=np.empty(len(points))
    for begin in range(0,len(points),chunk):
        p=points[begin:begin+chunk]
        upper,_=vertices.query(p,k=1,eps=0,workers=1)
        radius=np.nextafter(upper+max_half+1e-12,np.inf)
        candidates=segments.query_ball_point(p,radius,eps=0,workers=1,return_sorted=False)
        counts=np.fromiter(map(len,candidates),dtype=np.int64,count=len(p))
        if not counts.all():raise AssertionError('Vertex-bound segment ball unexpectedly empty')
        ids=np.concatenate(candidates)
        owner=np.repeat(np.arange(len(p)),counts)
        delta=p[owner]-a[ids]
        along=np.sum(delta*edge[ids],axis=1)/(lengths[ids]**2)
        perpendicular=abs(delta[:,0]*edge[ids,1]-delta[:,1]*edge[ids,0])/lengths[ids]
        before=np.hypot(delta[:,0],delta[:,1])
        remaining=p[owner]-b[ids]
        after=np.hypot(remaining[:,0],remaining[:,1])
        value=np.where(along<0,before,np.where(along>1,after,perpendicular))
        offsets=np.r_[0,np.cumsum(counts)[:-1]]
        result[begin:begin+len(p)]=np.minimum.reduceat(value,offsets)
    return result
