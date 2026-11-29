"""Declared ideal known terrain at nominal path stations, not future robot state."""
import copy
import numpy as np


class IdealTerrainProvider:
    def __init__(self,terrain,path):
        self.terrain=type(terrain).from_spec(copy.deepcopy(terrain.spec()))
        self.path=copy.deepcopy(path)
        self.terrain_spec=copy.deepcopy(terrain.spec());self.path_spec=copy.deepcopy(path.spec())
        self.pair_queries=0;self.normal_queries=0

    def query_pair(self,time_s,lead_s):
        time_s,lead_s=float(time_s),float(lead_s)
        if not np.isfinite(time_s) or time_s<0 or not np.isfinite(lead_s) or lead_s<0:
            raise ValueError('Finite nonnegative ideal nominal query clock required')
        current=np.asarray(self.path(time_s)[0],float);future=np.asarray(self.path(time_s+lead_s)[0],float)
        n0=np.asarray(self.terrain.normal_at(*current),float);n1=np.asarray(self.terrain.normal_at(*future),float)
        self.pair_queries+=1;self.normal_queries+=2
        return dict(current_xy=current,future_xy=future,current_normal=n0,future_normal=n1,
            current_query_time_s=time_s,future_query_time_s=time_s+lead_s,
            pair_query_number=self.pair_queries,normal_queries_total=self.normal_queries,
            source='Ideal analytic known terrain queried at declared nominal path stations; no physical futurestate/contact/load query.')

    __call__=query_pair
