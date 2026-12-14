import sys,unittest,struct
from pathlib import Path
from types import SimpleNamespace as N
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics/lynx_m20"
sys.path.insert(0,str(DRIVER))
from obstacle_state import costmap,cloud,status
H=N(frame_id="map",stamp=N(sec=1,nanosec=2))
class ObstacleTest(unittest.TestCase):
    def test_grid_raw_codes(self):
        s,_=costmap(N(header=H,info=N(width=2,height=2,resolution=.1),data=[0,100,-1,100]))
        self.assertEqual({-1:1,0:1,100:2},s["raw_cost_counts"])
        self.assertIsNone(s["safe_to_move"])
    def test_bad_grid(self):
        with self.assertRaises(ValueError):
            costmap(N(header=H,info=N(width=2,height=2,resolution=.1),data=[0]))
    def test_finite_points(self):
        m=N(header=H,width=2,height=1,point_step=12,row_step=24,is_bigendian=False,
            fields=[N(name=k,datatype=7,count=1,offset=i*4) for i,k in enumerate("xyz")],
            data=struct.pack("<6f",1,2,3,float("nan"),2,3))
        s,_=cloud(m)
        self.assertEqual(1,s["finite_sampled_points"])
        self.assertIsNone(s["safe_to_move"])
    def test_raw_status(self):
        s,_=status(N(state=0,error_code=0))
        self.assertIsNone(s["safe_to_move"])
        self.assertEqual(0,s["state_raw"])
