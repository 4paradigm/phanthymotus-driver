import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

here = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(here),str(here.parents[1])]
from experiment_history import HistoryCard
from common.vendor_runtime import DriverBundle


class HistoryTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.backend = Mock()
        self.card = HistoryCard(self.backend, Path(tmp.name)/'data'/'test.db')
        self.bundle = DriverBundle([self.card])

    def call(self, action, **kw):
        return self.bundle.dispatch(self.card.name, dict(action=action, **kw))

    def test_open_is_local_and_check_is_explicit(self):
        schema = self.card.get_tool()['inputSchema']
        self.assertEqual(schema['x-action-params']['open'].get('params'), [])
        self.assertEqual(self.call('open')['protocol'], schema['x-workbench']['protocol'])
        self.assertIn('一键复现', self.call('open')['html'])
        key = self.call('create',name='未完成',result='unknown')['id']
        self.assertNotIn('missing',self.call('list')['rows'][0])
        self.assertNotIn('missing',self.call('detail',id=key))
        self.assertEqual(self.call('check',id=key,revision=1)['missing'],['开始时间','结束时间','运行结果'])
        self.assertFalse(self.backend.mock_calls)
        with self.assertRaises(ValueError):
            self.call('execute',id=key)

    def test_crud_persistence_and_stale_edits(self):
        key = self.call('create',name='test',result='unknown')['id']
        self.call('update',id=key,revision=1,name='例一',result='ok',started='2026-11-01T10:00',
                  ended='2026-11-01T11:00',note='回顾')
        self.assertEqual(HistoryCard(self.backend,self.card.path).dispatch('detail',{'id':key})['note'],'回顾')
        result = self.call('check',id=key,revision=2)
        self.assertEqual(result,dict(missing=[],executed=False,snapshot_verified=False))
        with self.assertRaises(ValueError):
            self.call('check',id=key,revision=1)
        with self.assertRaises(ValueError):
            self.call('delete',id=key,revision=2)
        self.call('delete',id=key,revision=2,confirmed=True)
        self.assertEqual(self.call('list')['total'],0)

    def test_search_and_dates(self):
        for i in range(12):
            self.call('create',name='Test '+str(i),started='2026-12-01T10:20',result='fail')
        self.assertEqual(len(self.call('list',page=2)['rows']),2)
        self.assertEqual(self.call('list',q='test 1',result='fail')['total'],3)
        self.assertEqual(self.call('list',to='2026-11-30')['total'],0)
        with self.assertRaises(ValueError):
            self.call('create',name='x',started='2026-12-01',ended='2026-10-01',result='ok')

    def test_sync_keeps_source_immutable_and_preserves_notes(self):
        c = self.backend._snapshot_client.return_value
        c.base_url, c.timeout = 'http://example.invalid', 4
        raw = {'ExperimentMainList':[{'id':'abc','ExperimentName':'record','RunResult':False,
               'ScriptPath':'omitted','Errorinfo':'omitted','StartTime':'2026-10-01 09:10:00 '},{}]}
        c.opener.open.side_effect = lambda *a,**kw: io.BytesIO(json.dumps(raw).encode())
        dates = {'from':'2026-10-01','to':'2026-10-01'}
        self.assertEqual(self.call('sync',**dates),{'synced':1,'skipped':1})
        row = self.call('list')['rows'][0]
        self.assertNotIn('omitted',str(row))
        self.call('update',id=row['id'],revision=1,name='BAD',alias='local',note='only')
        self.assertEqual(self.call('detail',id=row['id'])['name'],'record')
        self.call('sync',**dates)
        rows = self.call('list')['rows']
        self.assertEqual(len(rows),1)
        self.assertEqual(rows[0]['note'],'only')
        self.call('delete',id=row['id'],revision=rows[0]['revision'],confirmed=True)
        self.assertEqual(c.opener.open.call_count,2)
        for request in c.opener.open.call_args_list:
            req = request.args[0]
            self.assertEqual(req.get_method(),'POST')
            self.assertTrue(req.full_url.startswith('http://example.invalid/v1/ExperimentalDataApi/GetAllExperimentMain?'))

    def test_stopped_and_invalid_sync(self):
        self.call('stop')
        with self.assertRaises(ValueError):
            self.call('list')
        self.call('start')
        with self.assertRaises(ValueError):
            self.call('sync',**{'from':'2025-12-31','to':'2026-01-01'})
        self.assertFalse(self.backend.mock_calls)
