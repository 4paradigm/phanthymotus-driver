import json
import math
import time
import unittest
from threading import Thread
from contextlib import contextmanager
from agilex.piper.trajectory import card
from common.vendor_runtime import DriverBundle, make_handler
from http.server import ThreadingHTTPServer
from http.client import HTTPConnection


def feedback():
    return dict(connected=True, fresh=True, busy=False, can_interface='fixture',
                feedback_time=time.time(), joints_deg=[30,55,-65,18,50,-12],
                joint_limits_deg=[[-180,180]]*6, motion_enabled=False,
                faults=dict(error_code=0,motor_faults=[],arm_status='NORMAL'))


@contextmanager
def endpoint(plugin):
    bundle = DriverBundle([plugin])
    handler = make_handler(lambda:bundle,'local-test','local-test')
    with ThreadingHTTPServer(('127.0.0.1',0),handler) as server:
        thread = Thread(target=server.serve_forever,args=(.02,))
        thread.start()
        try:
            yield server.server_port
        finally:
            server.shutdown()
            thread.join()


class Tests(unittest.TestCase):
    def test_local_driver_source(self):
        import sys
        import types
        from unittest.mock import patch
        # Windows lacks fcntl. The disconnected read path must not use any lock syscall.
        stub = {'fcntl':types.ModuleType('fcntl')} if sys.platform=='win32' else {}
        with patch.dict(sys.modules,stub):
            from agilex.piper.device import build_plugins
            plugins = build_plugins({'trajectory': {'enabled': True}}, 'test', None)
            bundle = DriverBundle(plugins)
            self.addCleanup(bundle.stop_all)
            r = bundle.dispatch(card.NAME, {'action':'get_status'})
            self.assertEqual(r['reason'],'driver_disconnected')
            self.assertIsNone(plugins[0].driver)

    def test_mcp(self):
        class Fixture:
            data = feedback()
        driver = Fixture()
        adapter = card.Card('fixture',lambda:driver.data)
        with endpoint(adapter) as local:
            def rpc(method,params):
                c = HTTPConnection('127.0.0.1',local,timeout=10)
                try:
                    c.request('POST','/mcp',json.dumps(dict(jsonrpc='2.0',id=2,method=method,params=params)))
                    return json.loads(c.getresponse().read())['result']
                finally:
                    c.close()
            tools = rpc('tools/list',{})['tools']
            self.assertEqual([t['name'] for t in tools],[card.NAME])
            def run(action):
                args = dict(action=action,instance_id='canvas',_trace_id='test')
                result = rpc('tools/call',dict(name=card.NAME,arguments=args))
                return json.loads(result['content'][0]['text'])
            driver.data = feedback()
            r = run('preview')
            self.assertEqual(r['state'],'preview_only',r)
            self.assertFalse(r['executed'])
            self.assertEqual(r['samples'],251)
            driver.data = dict(connected=False, fresh=False, can_interface='can0', joints_deg=None)
            self.assertEqual(run('get_status')['reason'],'driver_disconnected')
            self.assertEqual(run('execute')['state'],'blocked')
    def test_path(self):
        q,limits = card.validate(feedback(),'fixture')
        path,_ = card.preview(q,limits)
        self.assertEqual(path[0]['xyz_mm'],path[-1]['xyz_mm'])
        self.assertEqual(path[125]['xyz_mm'],path[0]['xyz_mm'])
        self.assertAlmostEqual(path[0]['joints_deg'][0],30)
        for pos,extent in zip(zip(*(p['xyz_mm'] for p in path)),(80,0,120)):
            self.assertAlmostEqual(max(pos)-min(pos),extent,delta=.1)
        for p in path:
            f = card.arm.fk(tuple(map(math.radians,p['joints_deg'])))[-1]
            self.assertLess(math.dist(card.arm.tip(f),p['xyz_mm']),.006)

    def test_feedback(self):
        for change,reason in [
            ({'fresh':False},'stale_feedback'),({'feedback_time':time.time()-1},'stale_feedback'),
            ({'busy':True},'driver_busy_or_unknown'),({'faults':None},'fault_or_unknown'),
            ({'joints_deg':[math.nan]*6},'invalid_feedback'),({'joints_deg':[]},'invalid_joints'),
            ({'joint_limits_deg':None},'invalid_limits'),
            ({'can_interface':'other'},'target_interface_unverified'),
            ({'joint_limits_deg':[[-1,1]]*6},'joint_limit')]:
            with self.subTest(change=change):
                r = card.Card('fixture',lambda:dict(feedback(),**change)).dispatch('preview',{})
                self.assertEqual(r['reason'],reason)
        self.assertEqual(card.Card('',feedback).dispatch('preview',{})['reason'],'target_interface_unverified')

    def test_no_forwarding(self):
        adapter = card.Card('fixture',lambda:self.fail('unexpected driver call'))
        for action,args in [('execute',{}),('set_joints',{}),('preview',{'duration_s':True}),
                            ('preview',{'width_mm':1000}),('preview',{'take_control':True})]:
            self.assertEqual(adapter.dispatch(action,args)['state'],'blocked')

    def test_timeout(self):
        def timeout():
            raise TimeoutError
        self.assertEqual(card.Card('fixture',timeout).dispatch('get_status',{})['reason'],'driver_unavailable')

    def test_demo_defaults_for_current_shanghai_pose(self):
        def snapshot():
            return dict(feedback(), joints_deg=[-3.187,86.937,-94.92,2.583,23.924,2.007])
        adapter = card.Card('fixture', snapshot, arm_side='left')
        schema = adapter.get_tool()['inputSchema']['properties']
        self.assertEqual(schema['width_mm']['default'],100)
        self.assertEqual(schema['height_mm']['default'],150)
        self.assertEqual(schema['height_mm']['maximum'],200)
        result = adapter.dispatch('preview',{})
        self.assertEqual(result['state'],'preview_only',result)
        self.assertEqual(result['arm'],'left')
        self.assertGreater(result['offline_servo_timing']['proposed_ms'],10000)
        self.assertFalse(result['motion_output'])
        result = adapter.dispatch('preview',{'width_mm':100,'height_mm':200})
        self.assertEqual(result['state'],'blocked')
        self.assertEqual(result['reason'],'ik_discontinuity')
