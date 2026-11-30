"""I114 preregistered offline scenic-anchor geometry planner; never in controller."""
from pathlib import Path
import argparse,heapq,hashlib,importlib.util,json,math,shutil,subprocess,sys
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
REG=HERE/'scenic_plan_registered_stage03';OUT=HERE/'scenic_plan_stage03'
def bind(p):p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 p.parent.mkdir(parents=True,exist_ok=True)
 with p.open('x') as f:json.dump(x,f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def settings():return json.loads((HERE/'scenic_plan_settings.json').read_text())
def register():
 from spherical_wheel.gazebo.mars import YARD
 sources=[Path(__file__),HERE/'scenic_plan_settings.json',HERE/'test_scenic_plan.py',ROOT/'src/spherical_wheel/gazebo/mars.py',ROOT/'src/spherical_wheel/gazebo/worlds.py']
 inputs=[*sorted(p for p in YARD.rglob('*') if p.is_file()),ROOT/'generated/model_config.json',HERE/'overview_registered_stage01/registration.json',HERE/'overview_stage01/report.json',HERE/'accepted12m_unrun_superseded_by_user_scope/receipt.json',HERE/'rejected77m_smoothing_before_physics/receipt.json',HERE/'scenic_validation_stage01/report.json',HERE/'scenic_plan_registered_stage01/registration.json']
 REG.mkdir(exist_ok=False)
 for p in sources:
  q=REG/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
 save(REG/'registration.json',dict(iteration='I-114',sources={str(p.relative_to(ROOT)):bind(p) for p in sources},inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},criteria=settings(),scope='Rootapproved scenicanchorregions/method/criteria frozen BEFORE new costmap/A*/spline reductions. No physics/case outcomes. Source-boundmapoverview informed broad anchors only; prior12m route is user-scope superseded UNRUN. Nativecontroller unchanged, planner offlineonly.'))
def verify():
 r=json.loads((REG/'registration.json').read_text())
 for n,v in {**r['sources'],**r['inputs']}.items():assert bind(ROOT/n)==v,n
 return r
def contracts():
 verify();r=subprocess.run([sys.executable,str(HERE/'test_scenic_plan.py')],cwd=ROOT,capture_output=True,text=True);save(REG/'contracts_receipt.json',dict(exit_code=r.returncode,stdout=r.stdout,stderr=r.stderr,scope='Four unique geometricplanner/trianglecontracts, no physics or fullrepositorysuite.'));print(r.stdout+r.stderr);raise SystemExit(r.returncode)
class TriangleIndex:
 """Exact local triangle candidates using axis-aligned XY bins."""
 def __init__(self,triangles,cell_m=.5):
  self.tri=np.asarray(triangles,float);self.cell=float(cell_m);self.bins={}
  lo=np.floor(self.tri[:,:,:2].min(axis=1)/self.cell).astype(int);hi=np.floor(self.tri[:,:,:2].max(axis=1)/self.cell).astype(int)
  for i,(a,b) in enumerate(zip(lo,hi)):
   for x in range(a[0],b[0]+1):
    for y in range(a[1],b[1]+1):self.bins.setdefault((x,y),[]).append(i)
 def candidates(self,p,margin=0.):
  a=np.floor((np.asarray(p)-margin)/self.cell).astype(int);b=np.floor((np.asarray(p)+margin)/self.cell).astype(int)
  return np.array(sorted({i for x in range(a[0],b[0]+1) for y in range(a[1],b[1]+1) for i in self.bins.get((x,y),())}),int)
 def top(self,xy):
  xy=np.asarray(xy,float);out=np.full(len(xy),-np.inf);keys=np.floor(xy/self.cell).astype(int)
  for key in set(map(tuple,keys)):
   ids=self.bins.get(key,());keep=np.all(keys==key,axis=1);p=xy[keep]
   if not len(ids):continue
   tri=self.tri[list(ids)];a=tri[:,0,:2];u=tri[:,1,:2]-a;v=tri[:,2,:2]-a;den=u[:,0]*v[:,1]-u[:,1]*v[:,0];good=np.abs(den)>1e-15;tri=tri[good];a=a[good];u=u[good];v=v[good];den=den[good]
   if not len(tri):continue
   delta=p[:,None,:]-a;bu=(delta[:,:,0]*v[None,:,1]-delta[:,:,1]*v[None,:,0])/den;bv=(u[None,:,0]*delta[:,:,1]-u[None,:,1]*delta[:,:,0])/den;inside=(bu>=-1e-12)&(bv>=-1e-12)&(bu+bv<=1.+1e-12)
   z=tri[None,:,0,2]+bu*(tri[None,:,1,2]-tri[None,:,0,2])+bv*(tri[None,:,2,2]-tri[None,:,0,2]);out[keep]=np.max(np.where(inside,z,-np.inf),axis=1)
  return out
 def clearance(self,p,cap=1.):
  ids=self.candidates(p,cap)
  if not len(ids):return cap
  tri=self.tri[ids,:,:2];point=np.asarray(p);best=cap
  signed=[]
  for k in range(3):
   a=tri[:,k];edge=tri[:,(k+1)%3]-a;delta=point-a;norm=np.sum(edge*edge,axis=1);u=np.divide(np.sum(delta*edge,axis=1),norm,out=np.zeros(len(tri)),where=norm>0);proj=a+np.clip(u,0,1)[:,None]*edge;best=min(best,float(np.linalg.norm(point-proj,axis=1).min()));signed.append(edge[:,0]*delta[:,1]-edge[:,1]*delta[:,0])
  signed=np.stack(signed,axis=1);area=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]);inside=(np.all(signed>=0,axis=1)|np.all(signed<=0,axis=1))&(abs(area)>1e-15)
  return 0. if inside.any() else best
def facet_field(yard,xx,yy):
 c=np.clip(np.floor((xx+yard.size/2)/yard.spacing).astype(int),0,yard.count-2);r=np.clip(np.floor((yard.size/2-yy)/yard.spacing).astype(int),0,yard.count-2);h=yard.heights;a,b,d,e=h[r,c],h[r,c+1],h[r+1,c],h[r+1,c+1]
 slope1=np.hypot((b-a)/yard.spacing,(b-e)/yard.spacing);slope2=np.hypot((e-d)/yard.spacing,(a-d)/yard.spacing)
 return np.degrees(np.arctan(np.maximum(slope1,slope2)))
def feature_bound_grid(yard,features,xs,ys):
 """Conservative triangle-AABB occupancy heuristic, not exact physics."""
 out=np.zeros((len(ys),len(xs)));cell=xs[1]-xs[0]
 for triangles in features.values():
  points=np.stack([triangles[:,0],triangles[:,1],triangles[:,2],triangles.mean(axis=1),(triangles[:,0]+triangles[:,1])/2,(triangles[:,1]+triangles[:,2])/2,(triangles[:,2]+triangles[:,0])/2],axis=1)
  above=np.max(points[:,:,2]-yard.heights_at(points[:,:,0],points[:,:,1]),axis=1)
  for tri,height in zip(triangles[above>.003],above[above>.003]):
   lo=tri[:,:2].min(axis=0)-cell/2;hi=tri[:,:2].max(axis=0)+cell/2;x0=max(0,int(np.floor((lo[0]-xs[0])/cell)));x1=min(len(xs)-1,int(np.ceil((hi[0]-xs[0])/cell)));y0=max(0,int(np.floor((lo[1]-ys[0])/cell)));y1=min(len(ys)-1,int(np.ceil((hi[1]-ys[0])/cell)))
   if x0<=x1 and y0<=y1:out[y0:y1+1,x0:x1+1]=np.maximum(out[y0:y1+1,x0:x1+1],height)
 return out
def astar(cost,blocked,start,goal,cell):
 h,w=cost.shape;start=tuple(start);goal=tuple(goal);g={start:0.};parent={};queue=[(math.dist(start,goal)*cell,0.,start)];closed=set();steps=[(-1,0),(0,-1),(0,1),(1,0),(-1,-1),(-1,1),(1,-1),(1,1)]
 while queue:
  _,distance,p=heapq.heappop(queue)
  if p in closed:continue
  if p==goal:
   path=[p]
   while p!=start:p=parent[p];path.append(p)
   return np.asarray(path[::-1],int),dict(expanded=len(closed),cost=distance)
  closed.add(p);y,x=p
  for dy,dx in steps:
   q=(y+dy,x+dx)
   if not(0<=q[0]<h and 0<=q[1]<w) or blocked[q]:continue
   if dx and dy and (blocked[y,q[1]] or blocked[q[0],x]):continue
   edge=cell*math.hypot(dx,dy)*(.5*(cost[p]+cost[q]));new=distance+edge
   if new<g.get(q,float('inf')):
    g[q]=new;parent[q]=p;heapq.heappush(queue,(new+math.dist(q,goal)*cell,new,q))
 raise RuntimeError('Scenicanchors not connected under frozen geometric criteria')
def simplify(points,blocked,xs,ys,settings):
 cell=xs[1]-xs[0];step=settings['simplify_line_sampling_m'];eps=settings['simplify_max_deviation_m']
 def legal(a,b):
  n=max(2,int(np.ceil(np.linalg.norm(b-a)/step))+1);p=np.linspace(a,b,n);ix=np.rint((p[:,0]-xs[0])/cell).astype(int);iy=np.rint((p[:,1]-ys[0])/cell).astype(int)
  return bool(np.all((ix>=0)&(ix<len(xs))&(iy>=0)&(iy<len(ys))) and not blocked[iy,ix].any())
 def cut(a,b):
  if b-a<2:return [a,b]
  ab=points[b]-points[a];u=np.clip(((points[a+1:b]-points[a])@ab)/(ab@ab),0,1);d=np.linalg.norm(points[a+1:b]-(points[a]+u[:,None]*ab),axis=1);j=int(np.argmax(d))+a+1
  if d.max()<=eps and legal(points[a],points[b]):return [a,b]
  if d.max()<1e-12:j=(a+b)//2
  return cut(a,j)[:-1]+cut(j,b)
 ids=cut(0,len(points)-1);sparse=points[ids];out=[sparse[0]]
 for a,b in zip(sparse[:-1],sparse[1:]):
  n=max(1,int(np.ceil(np.linalg.norm(b-a)/settings['spline_max_knot_spacing_m'])));out.extend(np.linspace(a,b,n+1)[1:])
 return np.asarray(out),ids
def erase_loops(nodes,max_arc_m=4.,cell_m=.1):
 out=[];lookback=int(np.ceil(max_arc_m/cell_m))+2
 for p in map(tuple,nodes):
  end=None
  for j in range(len(out)-1,max(-1,len(out)-lookback-1),-1):
   if out[j]!=p:continue
   section=np.asarray(out[j:]+[p],float);length=float(np.linalg.norm(np.diff(section,axis=0),axis=1).sum()*cell_m)
   if length<=max_arc_m+1e-12:end=j
   break
  if end is not None:out=out[:end+1]
  else:out.append(p)
 return np.asarray(out,int)
def smooth_polyline(points,sigma_m,resample_m,knot_m):
 from scipy.ndimage import gaussian_filter1d
 points=np.asarray(points,float);arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))];dist=np.linspace(0.,arc[-1],int(np.ceil(arc[-1]/resample_m))+1);raw=np.column_stack([np.interp(dist,arc,points[:,k]) for k in range(2)]);step=dist[1]-dist[0];pad=min(len(raw)-1,int(np.ceil(4*sigma_m/step))+3)
 extended=np.concatenate([2*raw[0]-raw[pad:0:-1],raw,2*raw[-1]-raw[-2:-pad-2:-1]])
 rounded=gaussian_filter1d(extended,sigma=sigma_m/step,axis=0,mode='nearest')[pad:pad+len(raw)];rounded[0]=raw[0];rounded[-1]=raw[-1]
 ar=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(rounded,axis=0),axis=1))];sample=np.linspace(0.,ar[-1],int(np.ceil(ar[-1]/knot_m))+1)
 return np.column_stack([np.interp(sample,ar,rounded[:,k]) for k in range(2)])
def run():
 verify();assert json.loads((REG/'contracts_receipt.json').read_text())['exit_code']==0;s=settings();OUT.mkdir(exist_ok=False)
 from scipy.ndimage import distance_transform_edt,maximum_filter,minimum_filter
 from spherical_wheel.gazebo.mars import MarsYard,feature_triangles,SplinePath
 import matplotlib;matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 yard=MarsYard();features=feature_triangles();indexes={n:TriangleIndex(t) for n,t in features.items()};x0,x1,y0,y1=s['grid_bounds_xy_m'];cell=s['grid_cell_m'];xs=np.arange(x0,x1+cell/2,cell);ys=np.arange(y0,y1+cell/2,cell);xx,yy=np.meshgrid(xs,ys);height=yard.heights_at(xx,yy);slope=facet_field(yard,xx,yy);feature=feature_bound_grid(yard,features,xs,ys);rough=maximum_filter(height,size=3)-minimum_filter(height,size=3);halfdiag=cell/math.sqrt(2)
 steep=slope>s['hard_facet_slope_deg'];oversize=feature>s['hard_feature_above_dem_m'];blocked=(distance_transform_edt(~steep,sampling=cell)<=s['steep_terrain_inflation_m']+halfdiag)|(distance_transform_edt(~oversize,sampling=cell)<=s['sphere_radius_m']+s['feature_extra_margin_m']+halfdiag)|(abs(xx)>yard.size/2-s['dem_edge_margin_m'])|(abs(yy)>yard.size/2-s['dem_edge_margin_m'])
 c=s['cost'];cost=c['base']+c['slope_squared_weight']*slope**2+c['above_preferred_slope_squared_weight']*np.maximum(slope-s['preferred_facet_slope_deg'],0)**2+c['feature_height_squared_weight']*(feature/c['feature_height_scale_m'])**2+c['roughness_squared_weight']*(rough/c['roughness_scale_m'])**2
 anchors=[];snap_receipts=[]
 for k,p in enumerate(np.asarray(s['anchors_world_xy_m'])):
  candidate=np.column_stack(np.nonzero(~blocked));xy=np.column_stack([xs[candidate[:,1]],ys[candidate[:,0]]]);dist=np.linalg.norm(xy-p,axis=1);eligible=np.flatnonzero(dist<=s['anchor_snap_radius_m']);eligible=eligible[np.argsort(dist[eligible],kind='stable')];selected=None
  for j in eligible:
   q=xy[j]
   if k==0 and min(index.clearance(q,cap=1.) for index in indexes.values())<s['spawn_any_feature_xy_clearance_m']:continue
   selected=candidate[j];break
  if selected is None:raise RuntimeError('No clear geometric anchor within declared snapradius: '+str(k))
  anchors.append(selected);actual=np.array([xs[selected[1]],ys[selected[0]]]);snap_receipts.append(dict(index=k,label=s['anchor_labels'][k],requested_world_xy_m=p.tolist(),actual_world_xy_m=actual.tolist(),snap_distance_m=float(np.linalg.norm(actual-p))))
 all_grid=[];leg_reports=[]
 for k,(a,b) in enumerate(zip(anchors[:-1],anchors[1:])):
  raw,info=astar(cost,blocked,a,b,cell);xy=np.column_stack([xs[raw[:,1]],ys[raw[:,0]]]);all_grid.extend(raw.tolist() if not all_grid else raw[1:].tolist());leg_reports.append(dict(index=k,from_label=s['anchor_labels'][k],to_label=s['anchor_labels'][k+1],raw_nodes=len(raw),raw_length_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()),**info))
 grid=erase_loops(all_grid,max_arc_m=s['local_spur_max_arc_m'],cell_m=cell);raw_xy=np.column_stack([xs[grid[:,1]],ys[grid[:,0]]]);validation_blocked=(distance_transform_edt(~steep,sampling=cell)<=s['rounding_acceptance_steep_inflation_m']+halfdiag)|(distance_transform_edt(~oversize,sampling=cell)<=s['rounding_acceptance_feature_inflation_m']+halfdiag)|(abs(xx)>yard.size/2-s['dem_edge_margin_m'])|(abs(yy)>yard.size/2-s['dem_edge_margin_m']);candidates=[]
 for candidate_id,sigma_m in enumerate(s['global_gaussian_sigma_candidates_m'],1):
  knots=smooth_polyline(raw_xy,sigma_m,s['global_smoothing_resample_m'],s['spline_max_knot_spacing_m']);path=SplinePath(knots,speed_m_s=s['nominal_speed_m_s'],start_s=s['start_s'],ramp_s=s['ramp_s']);arc=np.linspace(0,path.length_m,int(np.ceil(path.length_m/s['route_validation_spacing_m']))+1);parameter=np.interp(arc,path._arc,path._sigma);route=path.curve(parameter);d1=path.curve(parameter,1);d2=path.curve(parameter,2);norm=np.linalg.norm(d1,axis=1);curv=np.abs(d1[:,0]*d2[:,1]-d1[:,1]*d2[:,0])/norm**3;minimum_radius=float(1/curv.max());ix=np.rint((route[:,0]-xs[0])/cell).astype(int);iy=np.rint((route[:,1]-ys[0])/cell).astype(int);in_grid=(ix>=0)&(ix<len(xs))&(iy>=0)&(iy<len(ys));violations=int((~in_grid).sum())+int(validation_blocked[iy[in_grid],ix[in_grid]].sum());region_distance=[float(np.linalg.norm(route-np.asarray(a['actual_world_xy_m']),axis=1).min()) for a in snap_receipts];legal=violations==0 and max(region_distance)<=s['scenic_anchor_region_radius_m'] and norm.min()>1e-6;preferred=legal and minimum_radius>=s['preferred_curve_radius_m'];hard=legal and minimum_radius>=s['hard_minimum_curve_radius_m'];end=float(np.ceil((path.start_s+path.duration_s+s['goal_hold_s'])/s['control_dt_s'])*s['control_dt_s']);value=dict(candidate_id=candidate_id,gaussian_sigma_m=sigma_m,waypoints_world_xy_m=knots.tolist(),native_spec=path.spec(),physical_end_s=end,minimum_sampled_radius_m=minimum_radius,preferred_radius_design_pass=preferred,hard_radius_design_pass=hard,rounding_grid_violation_samples=violations,scenic_region_distances_m=region_distance,geometry_candidate_not_yet_exactcorridor_accepted=True,selection='Globalloop-erasedA*, odd-reflection Gaussianrounding; firstpreferredgridlegal, elsefirsthardlegal; allcandidatesretained, no physicaloutcomes.')
  save(OUT/f'rounding_candidate_{candidate_id:02d}.json',value);candidates.append(value)
 save(OUT/'anchors.json',snap_receipts);save(OUT/'leg_reports.json',leg_reports);np.savez_compressed(OUT/'preselection_arrays.npz',xs=xs,ys=ys,blocked=blocked,raw_route_xy_m=raw_xy)
 selected=next((v for v in candidates if v['preferred_radius_design_pass']),next((v for v in candidates if v['hard_radius_design_pass']),None))
 if selected is None:
  save(OUT/'selection_failure.json',dict(no_physics=True,reason='No declared globalrounding candidate meets grid/region/hardradius constraints',candidate_files=[f'rounding_candidate_{v["candidate_id"]:02d}.json' for v in candidates]));raise RuntimeError('No declared globalrounding candidate passes geometric design; preserve stage')
 knots=np.asarray(selected['waypoints_world_xy_m']);path=SplinePath(knots,speed_m_s=s['nominal_speed_m_s'],start_s=s['start_s'],ramp_s=s['ramp_s']);arc=np.linspace(0,path.length_m,int(np.ceil(path.length_m/s['route_validation_spacing_m']))+1);route=path.curve(np.interp(arc,path._arc,path._sigma));end=selected['physical_end_s']
 save(OUT/'spline_candidate_stage01.json',selected)
 np.savez_compressed(OUT/'planning_arrays.npz',xs=xs,ys=ys,height_m=height,facet_max_slope_deg=slope,feature_height_bound_m=feature,roughness_m=rough,cost=cost,blocked=blocked,raw_route_xy_m=raw_xy,spline_candidate_xy_m=route)
 fig,axs=plt.subplots(1,2,figsize=(16,9));extent=[-23.5,23.5,-23.5,23.5]
 for ax in axs:
  ax.imshow(yard.heights,extent=extent,origin='upper',cmap='terrain');ax.plot(raw_xy[:,0],raw_xy[:,1],c='cyan',lw=1,label='offlineA*');ax.plot(route[:,0],route[:,1],c='red',lw=1.5,label='nativeSplinecandidate');ax.scatter(np.array(snap_receipts and [v['actual_world_xy_m'] for v in snap_receipts])[:,0],np.array([v['actual_world_xy_m'] for v in snap_receipts])[:,1],c='white',s=25)
  for v in snap_receipts:ax.annotate(str(v['index']),v['actual_world_xy_m'],xytext=(5,5),textcoords='offset points',fontsize=9,bbox=dict(facecolor='white',alpha=.8,edgecolor='none'))
  ax.set(aspect='equal',xlabel='NativeworldX(m)',ylabel='NativeworldY(m)');ax.grid(alpha=.2);ax.legend(loc='lower right')
 axs[0].set_title('Full47×47m Marsworld: geometry-only scenic tour');axs[1].imshow(np.ma.masked_where(~blocked,blocked),extent=[xs[0]-.05,xs[-1]+.05,ys[0]-.05,ys[-1]+.05],origin='lower',cmap='Greys',alpha=.5,vmin=0,vmax=1);axs[1].set(xlim=(raw_xy[:,0].min()-2,raw_xy[:,0].max()+2),ylim=(raw_xy[:,1].min()-2,raw_xy[:,1].max()+2),title='LargeA*roundingbuffer; selectedSpline exactvalidation stillrequired');fig.tight_layout();fig.savefig(OUT/'scenic_route_candidate_map.png',dpi=180);plt.close(fig)
 report=dict(iteration='I-114',scope='Offlinegeometryrouteproposal only, not physicaldemo or exactcorridor acceptance.',criteria=s,anchors=snap_receipts,legs=leg_reports,grid_shape=list(cost.shape),blocked_fraction=float(blocked.mean()),raw_polyline_length_m=float(np.linalg.norm(np.diff(raw_xy,axis=0),axis=1).sum()),spline_candidate_length_m=path.length_m,spline_knots=len(knots),native_moving_duration_s=path.duration_s,physical_end_s=end,world_xy_span_m=np.ptp(route,axis=0).tolist(),candidate_minimum_spacing_sampled_m=float(np.linalg.norm(np.diff(route,axis=0),axis=1).min()),candidate_maximum_spacing_sampled_m=float(np.linalg.norm(np.diff(route,axis=0),axis=1).max()),spawn_feature_clearance_m={n:i.clearance(route[0],cap=1.) for n,i in indexes.items()},no_physics=True,no_case_outcomes_read=True,exactcorridor_validation_pending=True)
 save(OUT/'report.json',report);verify();save(OUT/'manifest.json',{p.name:bind(p) for p in OUT.iterdir() if p.is_file()});print(json.dumps({k:v for k,v in report.items() if k not in ['criteria','anchors','legs']},indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('action',choices=['register','contracts','run']);a=p.parse_args();{'register':register,'contracts':contracts,'run':run}[a.action]()
