from pathlib import Path
import copy,time,unittest
import numpy as np,yaml
from scheduler_v22 import make_route,IntervalSafety

class TimeSafetyTests(unittest.TestCase):
    def setUp(self):
        self.cfg=yaml.safe_load((Path(__file__).parent/'WAAM_Validator-main/tests/01/config.yaml').read_text())
        self.cfg['collision']['check_arm_envelope']=False
        self.robots=copy.deepcopy(self.cfg['robots'][:2])
        for r in self.robots:r['tcp_radius_mm']=1.
    def test_subdivision_finds_collision_between_coarse_midpoints(self):
        moving=make_route(np.array([-75.,0,0]),[],[],np.array([75.,0,0]),self.robots[0],self.cfg)
        parked=make_route(np.array([13.,0,0]),[],[],np.array([13.,0,0]),self.robots[1],self.cfg)
        safety=IntervalSafety(self.robots,self.cfg,time.perf_counter()+5)
        self.assertFalse(safety.safe(moving,0,0,parked,0,1))
        self.assertGreater(safety.samples,3)
    def test_time_separation_can_accept_overlapping_spatial_hulls(self):
        a=make_route(np.array([-200.,-200,0]),np.array([[-100.,0,0]]),np.array([[100.,0,0]]),np.array([-200.,-200,0]),self.robots[0],self.cfg)
        b=make_route(np.array([200.,-200,0]),np.array([[0.,-100,0]]),np.array([[0.,100,0]]),np.array([200.,-200,0]),self.robots[1],self.cfg)
        self.assertEqual(a.tcp.distance(b.tcp),0)
        safety=IntervalSafety(self.robots,self.cfg,time.perf_counter()+5)
        self.assertFalse(safety.safe(a,0,0,b,0,1))
        self.assertTrue(safety.safe(a,b.duration+1,0,b,0,1))
        t=np.linspace(0,a.duration+b.duration+1,10000)
        self.assertGreater(np.linalg.norm(a.at(t-b.duration-1)-b.at(t),axis=1).min(),2.)
    def test_route_keeps_deposition_coordinates_and_speed(self):
        a=np.array([[0.,0,1],[10.,0,1],[10.,10,1]]);b=np.array([[10.,0,1],[10.,10,1],[20.,10,1]])
        route=make_route(np.array([-400.,0,1]),a,b,np.array([-400.,0,1]),self.robots[0],self.cfg)
        indices=np.flatnonzero(route.modes==0)
        np.testing.assert_allclose(route.points[indices],a,atol=1e-9)
        np.testing.assert_allclose(route.points[indices+1],b,atol=1e-9)
        speeds=np.linalg.norm(np.diff(route.points,axis=0),axis=1)/np.diff(route.times)
        np.testing.assert_allclose(speeds[indices],self.cfg['process']['deposition_speed_mm_s'],rtol=1e-10)

if __name__=='__main__':unittest.main()
