import sys, tempfile, unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).parents[4]/'T800-C'/'nav2'))
from map_from_pcd import convert, write_map
class MapTests(unittest.TestCase):
 def test_height_filter_and_unknowns(self):
  pts=np.array([[x*.1,y*.1,0] for x in range(4) for y in range(3)] + [[1,1,4]],dtype=float)
  grid,origin,res=convert(pts,.1,-1,1,.2)
  self.assertGreater((grid==100).sum(),0); self.assertGreater((grid<0).sum(),0); self.assertEqual(res,.1)
 def test_writes_nav2_pair(self):
  with tempfile.TemporaryDirectory() as d:
   grid,origin,res=convert(np.array([[x*.1,y*.1,0] for x in range(4) for y in range(3)],float),.1,-1,1,.2)
   pgm,yaml=write_map(grid,origin,res,Path(d)/'map'); self.assertTrue(pgm.exists()); self.assertTrue(yaml.exists()); self.assertIn('resolution: 0.1',yaml.read_text())
if __name__=='__main__': unittest.main()
