"""I114 poster layout and view-only path-relative camera; never actuation."""
import numpy as np

def landmarks_for_line(line,definitions):
    lengths=np.linalg.norm(np.diff(np.asarray(line,float),axis=0),axis=1)
    arc=np.r_[0.,np.cumsum(lengths)]
    starts=np.asarray([item['start_arc_m'] for item in definitions],float)
    positions=np.asarray([item['world_xy_m'] for item in definitions],float)
    index=np.clip(np.searchsorted(starts,arc,side='right')-1,0,len(starts)-1)
    return positions[index]

def camera_azimuth(line, segment_ids, offset_deg=135., tau_s=2., max_rate_deg_s=15., dt=.005, actual_xy=None, landmark_by_vertex=None):
    edge=np.diff(np.asarray(line,float),axis=0)[np.asarray(segment_ids,int)]
    bearing=np.arctan2(edge[:,1],edge[:,0])+np.radians(offset_deg)
    if landmark_by_vertex is not None:
        if actual_xy is None:raise ValueError('Scenic camera needs actual recordedXY')
        selected=np.asarray(landmark_by_vertex,float)[np.asarray(segment_ids,int)]
        delta=selected-np.asarray(actual_xy,float)
        near=np.linalg.norm(delta,axis=1)<.5
        scenic=np.arctan2(delta[:,1],delta[:,0])
        bearing=np.where(near,bearing,scenic)
    target=np.degrees(np.unwrap(bearing))
    azimuth=np.empty(len(target));azimuth[0]=target[0]
    alpha=1-np.exp(-dt/tau_s)
    for i in range(1,len(target)):
        azimuth[i]=azimuth[i-1]+np.clip(alpha*(target[i]-azimuth[i-1]),-max_rate_deg_s*dt,max_rate_deg_s*dt)
    return azimuth

class MapCanvas:
    """North-up thumbnail of the original native DEM; visual scaling only."""
    def __init__(self,terrain,line,section_xy=(),size=580):
        from PIL import Image,ImageDraw
        from matplotlib.colors import LinearSegmentedColormap
        from spherical_wheel.gazebo.mars import feature_triangles
        self.size=size;self.half=terrain.size/2
        height=np.asarray(terrain.heights)
        self.height_range=[float(height.min()),float(height.max())]
        scaled=(height-height.min())/max(float(height.max()-height.min()),1e-12)
        colour=LinearSegmentedColormap.from_list('mars_native_elevation',['#3c2a21','#80533b','#c69360','#f0d3a2'])
        self.base=Image.fromarray((colour(scaled)[:,:,:3]*255).astype('uint8')).resize((size,size),Image.Resampling.BILINEAR)
        draw=ImageDraw.Draw(self.base)
        for key,triangles in feature_triangles().items():
            colour={'lava':(68,59,53),'rocks_big':(112,105,95),'rocks_medium':(149,137,117)}[key]
            for triangle in triangles:
                draw.polygon([tuple(x) for x in self.pixels(triangle[:,:2])],fill=colour)
        self.line=np.asarray(line,float)
        draw.line([tuple(x) for x in self.pixels(self.line)],fill=(255,167,45),width=3)
        for point,colour in [(self.line[0],(90,235,140)),(self.line[-1],(250,85,145))]:
            x,y=self.pixels(np.asarray(point)[None])[0];draw.ellipse((x-6,y-6,x+6,y+6),fill=colour,outline='white',width=1)
        for i,point in enumerate(section_xy):
            x,y=self.pixels(np.asarray(point)[None])[0];draw.text((x+3,y+3),str(i+1),fill='white',stroke_width=1,stroke_fill='black')
        draw.text((size-18,6),'N',fill='white',stroke_width=1,stroke_fill='black')
    def pixels(self,xy):
        xy=np.asarray(xy,float)
        return np.column_stack([(xy[:,0]+self.half)/(2*self.half)*(self.size-1),(self.half-xy[:,1])/(2*self.half)*(self.size-1)])
    def frame(self,xy,index):
        from PIL import ImageDraw
        image=self.base.copy();draw=ImageDraw.Draw(image)
        stride=max(1,index//1500)
        rows=np.arange(0,index+1,stride)
        if len(rows) and rows[-1]!=index:rows=np.r_[rows,index]
        trail=self.pixels(np.asarray(xy)[rows])
        if len(trail)>1:draw.line([tuple(point) for point in trail],fill=(40,235,255),width=2)
        x,y=self.pixels(np.asarray(xy)[index:index+1])[0]
        draw.ellipse((x-7,y-7,x+7,y+7),fill=(40,235,255),outline='white',width=2)
        return image
