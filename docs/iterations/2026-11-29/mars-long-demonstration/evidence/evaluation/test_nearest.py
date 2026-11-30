"""Synthetic adversarial checks for exact long-route geometry acceleration."""
from pathlib import Path
import unittest
import numpy as np
import nearest
import common as io
independent=io.module(Path(__file__).resolve().parents[1]/'verification/nearest.py','i114_independent_nearest_contract')

def brute(points,line):
    a,b=line[:-1],line[1:]
    d=b-a
    norm=np.sum(d*d,axis=1)
    good=norm>0
    a,d,norm=a[good],d[good],norm[good]
    residual=points[:,None,:]-a[None,:,:]
    fraction=np.clip(np.sum(residual*d[None,:,:],axis=2)/norm[None,:],0,1)
    return np.sqrt(np.min(np.sum((residual-fraction[:,:,None]*d[None,:,:])**2,axis=2),axis=1))

class CertifiedNearest(unittest.TestCase):
    def check(self,points,line):
        expected=brute(points,line)
        first=nearest.project(points,line,vertex_progress=np.arange(len(line)))
        second=independent.distances(points,line)
        np.testing.assert_allclose(first['distance_m'],expected,atol=1e-11,rtol=0)
        np.testing.assert_allclose(second,expected,atol=1e-11,rtol=0)
        self.assertTrue(np.all(first['candidate_count']>0))
    def test_hairpin_farfield_and_midsegment(self):
        line=np.array([[0.,0.],[50.,0.],[50.,.01],[0.,.01],[0.,10.],[50.,10.]])
        self.check(np.array([[25.,-.001],[25.,.005],[25.,1.],[-30.,3.],[80.,10.],[50.1,.005]]),line)
    def test_random_unequal_segments_duplicates_and_translation(self):
        rng=np.random.default_rng(9944)
        line=np.cumsum(rng.normal(size=(113,2))*rng.uniform(.001,3,size=(113,1)),axis=0)+[18.,-15.]
        line=np.insert(line,[8,54],line[[8,54]],axis=0)
        self.check(rng.uniform([-30.,-40.],[50.,50.],size=(400,2)),line)
    def test_polyline_endpoints_and_intersection(self):
        line=np.array([[0.,0.],[1.,1.],[0.,1.],[1.,0.],[1.,0.]])
        self.check(np.array([[.5,.5],[0.,0.],[1.,0.],[2.,0.],[.5,2.]]),line)
    def test_large_translation_numerical_margin(self):
        line=np.array([[0.,0.],[.002,0.],[.002,.002],[.006,.002]])+1e6
        self.check(np.array([[.001,.001],[.003,.001],[.01,.004]])+1e6,line)

if __name__=='__main__':unittest.main()
