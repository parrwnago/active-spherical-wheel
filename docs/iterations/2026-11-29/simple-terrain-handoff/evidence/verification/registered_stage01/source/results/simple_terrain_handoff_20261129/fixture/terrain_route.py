"""I109 exact compact C2 analytic terrain and a common straight reference.

No simulator is constructed here. The physical mesh and analytic kinematic
mirror derive from this same terrain object. Their facet approximation differs
and is quantified by the separate static validator, never assumed identical.
"""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path
import numpy as np

from spherical_wheel.terrain import Terrain

HERE = Path(__file__).resolve().parent
SETTINGS = json.loads((HERE/'settings.json').read_text())
FIXTURE_IDS = tuple(SETTINGS['fixture_ids'])
VISUAL_BOUNDS = tuple(SETTINGS['visual_bounds_m'])
PHYSICAL_MESH_BOUNDS = tuple(SETTINGS['physical_mesh_bounds_m'])
PROFILE_KNOTS = tuple(SETTINGS['profile_knots_m'])


def _smooth(u):
    """Quintic step, first derivative, second derivative and integral0..u."""
    u = float(u)
    return (u**3*(10.+u*(-15.+6.*u)),
            30.*u*u*(1.-u)**2,
            60.*u*(1.-u)*(1.-2.*u),
            u**4*(2.5+u*(-3.+u)))


def window_profile(x):
    """Compact C2 unit window W, W', W'' with exact flat outer segments."""
    a,b,c,d = PROFILE_KNOTS
    if x <= a or x >= d:
        return 0.,0.,0.
    if x < b:
        length=b-a;s,ds,dds,_=_smooth((x-a)/length)
        return s,ds/length,dds/(length*length)
    if x <= c:
        return 1.,0.,0.
    length=d-c;s,ds,dds,_=_smooth((x-c)/length)
    return 1.-s,-ds/length,-dds/(length*length)


def ramp_profile(x):
    """Height, longitudinal slope and curvature of the6deg ramp/plateau."""
    a,b,c,d = PROFILE_KNOTS
    grade=math.tan(math.radians(SETTINGS['maximum_grade_deg']))
    rise,fall=b-a,d-c
    if x <= a:
        return 0.,0.,0.
    if x < b:
        u=(x-a)/rise;s,ds,_,integral=_smooth(u)
        return grade*rise*integral,grade*s,grade*ds/rise
    middle_area=rise/2.+c-b
    if x <= c:
        return grade*(rise/2.+x-b),grade,0.
    if x < d:
        u=(x-c)/fall;s,ds,_,integral=_smooth(u)
        return grade*(middle_area+fall*(u-integral)),grade*(1.-s),-grade*ds/fall
    return grade*(middle_area+fall/2.),0.,0.


class SimpleTerrain(Terrain):
    """Result-owned exact fixture; use this class' from_spec for restoration.

    Nonflat specs contain a deliberately custom feature type so accidentally
    passing them to generic Terrain.from_spec raises instead of silently
    substituting flat terrain. No core Terrain feature registry is modified.
    """
    def __init__(self, fixture_id):
        if fixture_id not in FIXTURE_IDS:
            raise ValueError('One fixed I109 fixture ID required')
        descriptions={
            'flat':'Level mesh control, nominal friction, no other terrain features.',
            'ramp':'Exactly flat approach, C2 longitudinal6deg ramp, elevated flat plateau.',
            'bank':'Exactly flat approach/exit, compact C2 transverse6deg bank; centerline stays level.'}
        super().__init__(name='i109_'+fixture_id,description=descriptions[fixture_id])
        self.fixture_id=fixture_id
        self.is_flat=fixture_id=='flat'
        self.features=[] if self.is_flat else [dict(type='i109_c2_'+fixture_id,
            profile_knots_m=list(PROFILE_KNOTS),maximum_grade_deg=SETTINGS['maximum_grade_deg'])]

    def evaluate(self,x,y):
        x,y=float(x),float(y)
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('Finite fixture coordinates required')
        if self.fixture_id=='flat':
            return 0.,0.,0.,0.,0.,0.
        if self.fixture_id=='ramp':
            h,gx,hxx=ramp_profile(x)
            return h,gx,0.,hxx,0.,0.
        w,wx,wxx=window_profile(x)
        grade=math.tan(math.radians(SETTINGS['maximum_grade_deg']))
        return grade*y*w,grade*y*wx,grade*w,grade*y*wxx,grade*wx,0.

    def spec(self):
        value=super().spec()
        value.update(fixture_kind='I109_exact_C2',fixture_id=self.fixture_id,
            fixture_source='results/simple_terrain_handoff_20261129/fixture/terrain_route.py',
            support_model='Analytic evaluate for kinematics; Gazebo mesh samples same evaluate. Facet differences quantified separately.',
            profile_knots_m=list(PROFILE_KNOTS),maximum_grade_deg=SETTINGS['maximum_grade_deg'])
        return value

    @classmethod
    def from_spec(cls,spec):
        if spec.get('fixture_kind')!='I109_exact_C2':
            raise ValueError('Exact I109 fixture specification required')
        obj=cls(spec['fixture_id'])
        if obj.spec()!=spec:
            raise ValueError('I109 fixture settings/specification changed')
        return obj


def make_terrain(fixture_id):
    return SimpleTerrain(fixture_id)


def terrain_from_spec(spec):
    return SimpleTerrain.from_spec(spec)


def make_route():
    from spherical_wheel.offroad_experiments import ReferencePath
    route=ReferencePath(**SETTINGS['route'])
    route.goal_hold_s=float(SETTINGS['goal_hold_s'])
    route.total_duration_s=float(SETTINGS['total_duration_s'])
    route.planned_stop_s=float(SETTINGS['planned_stop_s'])
    route.kind='i109_straight_cruise'
    route.route_id='straight'
    if route.cruise_speed_m_s!=SETTINGS['planned_cruise_speed_m_s']:
        raise ValueError('Frozen route cruise speed is inconsistent')
    return route


def world_options():
    """Keyword arguments for GazeboWorkspace; all fixtures use mesh ground."""
    return dict(ground='mesh',heightmap_cell_m=float(SETTINGS['mesh_cell_m']),
        plant_options=dict(visual_bounds=VISUAL_BOUNDS,
            ground_check_points=copy.deepcopy(SETTINGS['ground_check_points_m'])))


def read_obj_mesh(path):
    """Read the exact generated physical OBJ for validation/display; no physics."""
    vertices,faces,normals=[],[],[]
    for line in Path(path).read_text().splitlines():
        pieces=line.split()
        if not pieces:
            continue
        if pieces[0]=='v':
            vertices.append([float(x) for x in pieces[1:4]])
        elif pieces[0]=='vn':
            normals.append([float(x) for x in pieces[1:4]])
        elif pieces[0]=='f':
            if len(pieces)!=4:
                raise ValueError('Only registered triangular mesh faces are supported')
            faces.append([int(x.split('/')[0])-1 for x in pieces[1:4]])
    vertices,faces,normals=np.asarray(vertices,float),np.asarray(faces,int),np.asarray(normals,float)
    if vertices.ndim!=2 or vertices.shape[1]!=3 or faces.ndim!=2 or faces.shape[1]!=3:
        raise ValueError('Generated terrain OBJ is not a triangle mesh')
    if np.any(faces<0) or np.any(faces>=len(vertices)):
        raise ValueError('Generated terrain OBJ has invalid face indices')
    return vertices,faces,normals
