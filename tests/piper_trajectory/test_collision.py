import unittest
from math import dist
from agilex.piper.trajectory import collision as c
from .sim import Simulation
from agilex.piper.trajectory.arm import HOME


class CollisionTests(unittest.TestCase):
    def test_segments(self):
        for a,b,d,e,expected in [
            ((0,0,0),(10,0,0),(3,-1,0),(3,1,0),0),
            ((0,0,0),(10,0,0),(3,2,0),(12,2,0),2),
            ((0,0,0),(0,0,0),(3,4,0),(3,4,0),5),
            ((0,0,0),(10,0,0),(5,3,0),(5,3,0),3)]:
            self.assertAlmostEqual(dist(*c.closest(a,b,d,e)),expected)

    def test_diagnostics(self):
        s=Simulation()
        for name in ('self','dual','obstacle'):
            r=s.dispatch('test_'+name,{})
            self.assertEqual(r['hits'],[name])
            self.assertEqual(r['state'],'rejected')
            self.assertLessEqual(r['clearance'][name]['gap_mm'],c.MARGIN)
            self.assertEqual(s.state['state'],'idle')

    def test_both(self):
        s=Simulation()
        self.assertFalse(s.dispatch('execute_both',{})['hits'])
        self.assertEqual(s.dispatch('test_self',{})['reason'],'busy')
        self.assertTrue(s.dispatch('stop',{})['both'])
        self.assertEqual(s.state['state'],'cancelled')

    def test_table_and_sphere(self):
        self.assertTrue(c.inspect_pose(HOME,HOME,(0,0,40,20))['obstacle']['blocked'])
        self.assertFalse(c.inspect_pose(HOME,HOME)['dual']['blocked'])
        self.assertEqual(c.mirror(c.mirror((1,2,3))),(1,2,3))
