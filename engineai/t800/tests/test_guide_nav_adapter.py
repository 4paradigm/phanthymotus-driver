import sys, unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parents[1]))
from guide_nav_adapter import *
class Nav:
 def __init__(self): self.i=0; self.c=[]
 def send_goal(self,x,y,yaw): self.i+=1; self.c.append(('send',x,y,yaw)); return {'goal_uuid':f'u{self.i}'}
 def cancel_goal(self,u): self.c.append(('cancel',u))
class A(unittest.TestCase):
 def setUp(self):
  self.n=Nav(); self.a=T800GuideNavAdapter({'P1':{'map_id':'m','map_version':'v','x_m':1,'y_m':2,'yaw_rad':0}},self.n,GuideMap('m','v',True))
 def test_bind_and_stale_callback(self):
  r=self.a.navigate_to_tag('P1','a','m','v'); self.assertEqual(r['goal_uuid'],'u1'); self.assertFalse(self.a.callback('old','u1','succeeded')['accepted']); self.assertTrue(self.a.callback('a','u1','succeeded')['accepted'])
 def test_map_and_lease(self):
  with self.assertRaises(GuideAdapterError): self.a.navigate_to_tag('P1','a','m','bad')
  r=self.a.navigate_to_tag('P1','a','m','v'); self.assertFalse(self.a.lease.receive('old',(0,0,0))['accepted']); self.assertTrue(self.a.lease.receive(r['goal_uuid'],(.1,0,0))['accepted']); self.a.stop_nav('a',r['goal_uuid']); self.assertEqual(self.n.c[-1],('cancel','u1'))
 def test_no_localization(self):
  self.a.map_state=GuideMap('m','v',False)
  with self.assertRaises(GuideAdapterError): self.a.navigate_to_tag('P1','a','m','v')
if __name__=='__main__': unittest.main()
