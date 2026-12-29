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

    def test_canvas_schema(self):
        schema = self.card.get_tool()['inputSchema']
        self.assertNotIn('x-workbench', schema)
        actions = schema['properties']['action']['enum']
        self.assertEqual(actions, ['list','create','update','delete','check','sync'])
        for key in actions:
            meta = schema['x-action-params'][key]
            self.assertTrue(set(meta['required']) <= set(meta['params']) <= set(schema['properties']))
        self.assertFalse(self.backend.mock_calls)

    def test_crud_by_name_and_explicit_check(self):
        self.call('create', name=' A ', note='原文')
        for name in ['A', ' A ', '', '  ']:
            with self.assertRaises(ValueError):
                self.call('create', name=name)
        for new in ['', 'A']:
            with self.assertRaises(ValueError):
                self.call('update', name='A', new_name=new)
        self.call('update', name='A', new_name='B', started='2026-11-01T10:00',
                  ended='2026-11-01T11:00', result='ok')
        self.call('update', name='B', new_name='C', result='default', note='副本')
        rows = HistoryCard(self.backend,self.card.path).dispatch('list',{})['rows']
        self.assertEqual([r['name'] for r in rows], ['C','B','A'])
        self.assertEqual([r['note'] for r in rows], ['副本','原文','原文'])
        self.assertNotIn('missing', str(rows))
        self.assertEqual(self.call('check', name='A')['missing'], ['开始时间','结束时间','运行结果'])
        self.assertEqual(self.call('check', name='C'), dict(name='C',missing=[],executed=False,snapshot_verified=False))
        for args in [{}, {'confirm':'B'}, {'confirm':True}]:
            with self.assertRaises(ValueError):
                self.call('delete', name='A', **args)
        self.call('delete', name='A', confirm='A')
        self.assertEqual(self.call('list')['total'],2)
        for action in ('check','delete','update','execute'):
            with self.assertRaises(ValueError):
                self.call(action, name='A', confirm='A', new_name='D')
        self.assertFalse(self.backend.mock_calls)

    def test_legacy_names(self):
        db = self.card.connect()
        with db:
            db.execute('DROP INDEX history_names')
            for i, name in enumerate(['A','A','A (2)','']):
                db.execute("INSERT INTO history(id,name,started,ended,result) VALUES(?,?,'','','unknown')",
                           (str(i), name))
        db.close()
        self.assertEqual({r['name'] for r in self.call('list')['rows']}, {'A','A (2)','A (3)','未命名'})
        self.assertEqual(self.call('list')['total'],4)

    def test_search_and_dates(self):
        for i in range(12):
            self.call('create',name='Test '+str(i),started='2026-12-01T10:20',result='fail')
        self.assertEqual(len(self.call('list',page=2)['rows']),2)
        self.assertEqual(self.call('list',q='test 1',result='fail')['total'],3)
        self.assertEqual(self.call('list',q='none')['total'],0)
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
        self.call('update',name='record',new_name='local',note='only')
        raw['ExperimentMainList'].append({'id':'different','ExperimentName':'record'})
        self.call('sync',**dates)
        rows = {r['name']: r for r in self.call('list')['rows']}
        self.assertNotIn('omitted',str(rows))
        self.assertEqual(set(rows), {'local','record','record (2)'})
        self.assertEqual(rows['local']['note'],'only')
        self.call('delete',name='record',confirm='record')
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
