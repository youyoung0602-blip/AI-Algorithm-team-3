import csv,tempfile,unittest
from pathlib import Path
import numpy as np,yaml
from shapely.geometry import box,LineString
from heuristic_v18 import Budget,choose_paths,safe_serial_schedule,certify_static_cell

class HeuristicTests(unittest.TestCase):
    def setUp(self):
        self.config=yaml.safe_load((Path(__file__).parent/'WAAM_Validator-main/tests/01/config.yaml').read_text())
    def test_thin_wall_and_hole_shape_thresholds(self):
        poly=box(-60,-60,60,60).difference(box(-52,-52,52,52))
        paths,m,_=choose_paths(poly,self.config,Budget(0))
        self.assertTrue(paths)
        self.assertGreaterEqual(m['coverage'],.98)
        self.assertGreaterEqual(m['iou'],.98)
        self.assertLessEqual(m['overfill'],.03)
    def test_disconnected_paths_use_travel_not_deposition(self):
        paths=[LineString([[-20,0],[0,0]]),LineString([[20,0],[40,0]])]
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as tmp:
            path=Path(tmp)/'trajectory.csv'
            result=safe_serial_schedule([(0,1.,paths)],np.array([[-20,0,0],[40,0,2]]),self.config,Budget(0),path)
            self.assertAlmostEqual(sum(result['deposition_s'].values()),40/8)
            with path.open() as f:rows=list(csv.DictReader(f))
            self.assertEqual({int(r['robot_id']) for r in rows},{1,2,3})
            for rid in [1,2,3]:
                times=[float(r['time_s']) for r in rows if int(r['robot_id'])==rid]
                self.assertTrue(all(b>a for a,b in zip(times,times[1:])))
    def test_unsafe_home_geometry_fails_closed(self):
        robots=self.config['robots']
        robots[1]['home_xyz_mm']=robots[0]['home_xyz_mm'].copy()
        with self.assertRaises(RuntimeError):
            certify_static_cell(robots,np.array([[-50,-50],[50,50]]),self.config)

if __name__=='__main__':unittest.main()
