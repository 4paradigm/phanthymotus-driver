import unittest
from . import sim


class TestEight(unittest.TestCase):
    def test_agent_request_and_status(self):
        c = sim.Simulation()
        bundle = sim.DriverBundle([c])
        def call(action, **params):
            return bundle.dispatch(sim.NAME,dict(action=action,_trace_id='test',
                                                instance_id='canvas-test',**params))
        run = call('execute',width_mm=80,height_mm=120,duration_s=10)
        self.assertEqual(run['state'],'running')
        self.assertEqual(call('execute')['reason'],'busy')
        self.assertEqual(call('get_status')['task_id'],run['task_id'])
        self.assertEqual(call('stop')['state'],'cancelled')
        rejected = call('execute',_unknown=True)
        self.assertEqual(rejected['fields'],['_unknown'])
        self.assertNotEqual(rejected['task_id'],run['task_id'])
        self.assertEqual(call('get_status'),rejected)

    def test_geometry(self):
        p = sim.plan()
        self.assertEqual(len(p),10001)
        self.assertEqual(p[0],p[5000])
        self.assertEqual(p[0],p[-1])
        self.assertTrue(all(y==0 for x,y,z in p))
        for axis,limit in [(0,40),(2,60)]:
            self.assertAlmostEqual(max(v[axis] for v in p),limit,places=3)
            self.assertAlmostEqual(min(v[axis] for v in p),-limit,places=3)
        sim.check(p)

    def test_limits(self):
        for args,reason in [({'height_mm':160,'duration_s':20},'fixture'),
                            ({'duration_s':3},'speed'),({'width_mm':True},'width_mm')]:
            with self.assertRaisesRegex(ValueError,reason):
                sim.check(sim.plan(**args))

    def test_busy(self):
        c = sim.Simulation()
        self.assertEqual(c.dispatch('execute',{})['state'],'running')
        self.assertEqual(c.dispatch('execute',{})['reason'],'busy')
        self.assertEqual(c.dispatch('stop',{})['state'],'cancelled')
        self.assertEqual(c.dispatch('execute',{'arm':'right'})['state'],'rejected')


if __name__=='__main__':
    unittest.main()
