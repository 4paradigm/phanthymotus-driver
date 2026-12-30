from datetime import date
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from urllib.parse import parse_qs, urlsplit

here = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(here),str(here.parents[1])]
from experiment_history import HistoryCard
from device import ISWClient
from common.vendor_runtime import DriverBundle


class HistoryTests(unittest.TestCase):
    def setUp(self):
        self.today = date.today().isoformat()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.backend = Mock()
        self.backend.snapshot_client.side_effect = ValueError('未配置 ISW')
        self.card = HistoryCard(self.backend, Path(tmp.name)/'data'/'test.db')
        self.bundle = DriverBundle([self.card])

    def call(self, action, **kw):
        return self.bundle.dispatch(self.card.name, dict(action=action, **kw))

    def test_canvas_schema(self):
        schema = self.card.get_tool()['inputSchema']
        self.assertNotIn('x-workbench', schema)
        actions = schema['properties']['action']['enum']
        self.assertEqual(actions, ['list','steps','settings','folder','delete'])
        self.assertEqual(set(schema['x-action-params']), set(actions))
        self.assertFalse({'q','page','new_name','started','ended','result','note'} & set(schema['properties']))
        self.assertIn('cursor', schema['properties'])
        self.assertIn('cursor', schema['x-action-params']['list']['params'])
        self.assertIn('search', schema['x-action-params']['list']['params'])
        confirm = schema['properties']['confirm']
        self.assertEqual(confirm['type'], 'boolean')
        self.assertIs(confirm['default'], False)
        self.assertEqual(confirm['enum'], [False, True])
        self.assertEqual(confirm['oneOf'], [{'const': False, 'title': 'F'}, {'const': True, 'title': 'T'}])
        for key in actions:
            meta = schema['x-action-params'][key]
            self.assertTrue(set(meta['required']) <= set(meta['params']) <= set(schema['properties']))
        self.assertFalse(self.backend.mock_calls)

    def seed_existing(self, name, note='', started='', ended='', result='unknown'):
        db = self.card.connect()
        try:
            with db:
                db.execute("INSERT INTO history(id,name,note,started,ended,result) VALUES(?,?,?,?,?,?)",
                           (name, name, note, started, ended, result))
        finally:
            db.close()

    def test_create_rejected(self):
        with self.assertRaises(ValueError):
            self.call('create', name='new')
        self.assertEqual(self.call('list')['total'], 0)

    def test_existing_records_and_confirmed_delete(self):
        self.seed_existing('A', note='原文')
        self.seed_existing('B', note='原文', started=self.today+' 10:00:00', ended=self.today+' 11:00:00', result='ok')
        self.seed_existing('C', note='副本', started=self.today+' 10:00:00', ended=self.today+' 11:00:00', result='ok')
        with self.assertRaisesRegex(ValueError, '操作不支持'):
            self.call('update', name='A', new_name='D', note='修改')
        rows = HistoryCard(self.backend,self.card.path).dispatch('list',{})['rows']
        self.assertEqual([r['name'] for r in rows], ['C','B','A'])
        self.assertEqual([r['note'] for r in rows], ['副本','原文','原文'])
        for action in ('reproduce', 'review_metadata'):
            with self.assertRaisesRegex(ValueError, '操作不支持'):
                self.call(action, name='C')
        for args in [{}, {'confirm':False}, {'confirm':'A'}, {'confirm':1}]:
            with self.assertRaises(ValueError):
                self.call('delete', name='A', **args)
        self.call('delete', name='A', confirm=True)
        self.assertEqual(self.call('list')['total'],2)
        for action in ('delete','update','execute'):
            with self.assertRaises(ValueError):
                self.call(action, name='A', confirm=True, new_name='D')

    @patch("experiment_history.DB_TIMEOUT_SECONDS", 0.05)
    def test_sync_contended_returns_only_committed_records(self):
        self.seed_existing("saved")
        client = self.mock_client()
        client.opener.open.return_value = io.BytesIO(b'{"ExperimentMainList":[]}')
        writer = self.card.connect()
        self.addCleanup(writer.close)
        writer.execute("BEGIN IMMEDIATE")
        writer.execute("UPDATE history SET name='uncommitted'")
        result = self.call("list")
        self.assertIn("仅显示本地记录", result["warning"])
        self.assertEqual([r["name"] for r in result["rows"]], ["saved"])
        with self.assertRaisesRegex(ValueError, "暂不可用"):
            self.call("delete", name="saved", confirm=True)
        writer.rollback()
        client.opener.open.return_value = io.BytesIO(b'{"ExperimentMainList":[]}')
        self.assertEqual(self.call("list")["total"], 1)

    @patch("experiment_history.DB_TIMEOUT_SECONDS", 0.05)
    def test_exclusive_lock_reports_retry_then_recovers(self):
        self.seed_existing("saved")
        writer = self.card.connect()
        self.addCleanup(writer.close)
        writer.execute("BEGIN EXCLUSIVE")
        with self.assertRaisesRegex(ValueError, "稍后重试"):
            self.call("list")
        writer.rollback()
        self.assertEqual(self.call("list")["rows"][0]["name"], "saved")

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
            self.seed_existing('Test '+str(i),started=self.today+'T10:20',result='fail')
        first = self.call('list')
        second = self.call('list', cursor=first['next_cursor'])
        self.assertEqual(len(second['rows']), 2)
        self.assertFalse(second['next_cursor'])
        self.assertEqual(len({r['name'] for r in first['rows'] + second['rows']}), 12)
        self.assertEqual(self.backend.snapshot_client.call_count, 1)
        self.assertIn('仅显示本地', first['warning'])
        self.assertEqual(self.call('list',search='test 1',result='fail')['total'],3)
        self.assertEqual(self.call('list',search='none')['total'],0)

    def mock_client(self):
        client = ISWClient("http://example.invalid", 4)
        client.opener = Mock()
        self.backend.snapshot_client.side_effect = None
        self.backend.snapshot_client.return_value = client
        return client

    def test_sync_keeps_source_immutable_and_preserves_notes(self):
        c = self.mock_client()
        raw = {'ExperimentMainList':[{'id':'abc','ExperimentName':'record','RunResult':False,
               'ScriptPath':'omitted','Errorinfo':'omitted','StartTime':'2026-10-01 09:10:00 '},{}]}
        c.opener.open.side_effect = lambda *a,**kw: io.BytesIO(json.dumps(raw).encode())
        dates = {'from':'2026-10-01','to':'2026-10-01'}
        first = self.call('list', **dates)
        self.assertEqual((first['synced'], first['skipped']), (1, 1))
        self.assertEqual(first['rows'][0]['result'], 'unknown')
        self.seed_existing('local', note='only', started='2026-10-01 09:10:00')
        raw['ExperimentMainList'].append({'id':'different','ExperimentName':'record','StartTime':'2026-10-01 11:00:00'})
        rows = {r['name']: r for r in self.call('list', **dates)['rows']}
        self.assertNotIn('omitted',str(rows))
        self.assertEqual(set(rows), {'local','record','record (2)'})
        self.assertEqual(rows['local']['note'],'only')
        self.call('delete',name='record',confirm=True)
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
            self.call('list',**{'from':'2026-12-31','to':'2026-01-01'})
        self.backend.snapshot_client.assert_not_called()
        self.assertEqual(self.backend.is_configured.call_count, 2)

    def test_history_rejects_error_codes_without_disclosing_server_text(self):
        client = self.mock_client()
        client.opener.open.return_value = io.BytesIO(
            b'{"code":3,"message":"private","ExperimentMainList":[]}')
        result = self.call('list')
        self.assertIn('查询失败', result['warning'])
        self.assertNotIn('private', str(result))

    def test_cross_year_and_offline(self):
        client = self.mock_client()
        client.opener.open.side_effect = [
            io.BytesIO(b'{"ExperimentMainList":[]}'), io.BytesIO(b'{"ExperimentMainList":[]}'),
            TimeoutError(), io.BytesIO(b'x' * 4194305), io.BytesIO(b'bad'),
            io.BytesIO(b'{"IsSuccess":false,"ExperimentMainList":[]}')]
        dates = {'from':'2025-12-31','to':'2026-01-01'}
        self.assertEqual(self.call('list', **dates)['synced'], 0)
        urls = [c.args[0].full_url for c in client.opener.open.call_args_list]
        self.assertIn('EndTime=2025-12-31', urls[0])
        self.assertIn('StartTime=2026-01-01', urls[1])
        self.seed_existing('keep')
        for msg in ['超时', '4 MiB', '格式无效', '查询失败']:
            data = self.call('list', **{'to':'2026-11-20'})
            self.assertIn(msg, data['warning'])
        db = self.card.connect()
        self.addCleanup(db.close)
        self.assertEqual(db.execute('SELECT name FROM history').fetchone()[0], 'keep')
        self.assertEqual(client.opener.open.call_count, 6)

    def test_removed_actions_and_default_range(self):
        for action in ('check','sync','reproduce'):
            with self.assertRaises(ValueError):
                self.call(action)
        client = self.mock_client()
        client.opener.open.side_effect = lambda *a, **kw: io.BytesIO(b'{"ExperimentMainList":[]}')
        data = self.call('list')
        self.assertEqual(data['sync_from'], self.today[:4] + '-01-01')
        self.assertEqual(data['sync_to'], self.today)

    def test_calendar_range_and_short_dates(self):
        self.seed_existing('old', started=f'{date.today().year-1}-12-31 12:00:00')
        self.seed_existing('today', started=self.today+' 12:00:00')
        self.assertEqual([r['name'] for r in self.call('list')['rows']], ['today'])
        result = self.call('list', **{'from': '2026-12-1', 'to': '2026-12-8'})
        self.assertEqual((result['sync_from'], result['sync_to']), ('2026-12-01','2026-12-08'))
        self.assertEqual(self.call('list', to='2025-7-1')['sync_from'], '2025-01-01')
        with self.assertRaisesRegex(ValueError, '有效日期'):
            self.call('list', to='2026-2-29')

    def diagnostic_client(self, *responses):
        self.backend.snapshot_client.side_effect = None
        client = self.backend.snapshot_client.return_value
        client.base_url, client.timeout = 'http://example.invalid', 3
        client.opener.open.side_effect = [
            io.BytesIO(json.dumps(response).encode()) for response in responses]
        return client, dict(folder_path='demo/档案', protocol_name='test & demo',
                            protocol_start_time='2026-12-29 09:00:00')

    def test_workflow_diagnostics(self):
        client, args = self.diagnostic_client(
            {'IsSuccess': True, 'InfoStr': json.dumps([{'Label':'secret'}])},
            {'isSuccess': True, 'infoStr': {'Options': {'Title': 'secret'}}})
        steps = self.call('steps', **args, user_name='hidden')
        settings = self.call('settings', **args)
        self.assertEqual(steps['info_shape']['first']['fields']['Label'], 'str')
        self.assertIn('Title', str(settings['info_shape']))
        self.assertNotIn('secret', str([steps, settings]))
        for call, action in zip(client.opener.open.call_args_list, ['Step', 'Setting']):
            request = call.args[0]
            self.assertEqual(request.get_method(), 'GET')
            url = urlsplit(request.full_url)
            self.assertEqual(url.path, '/v1/LhsInstrument/GetWorkFlow'+action+'Info')
            self.assertEqual(parse_qs(url.query), dict(id=['0'], FolderPath=[args['folder_path']],
                ProtocolName=[args['protocol_name']], ProtocolStartTime=[args['protocol_start_time']]))
        self.assertFalse(self.card.path.exists())

    def test_folder_diagnostic_reads_one_response_only(self):
        client, args = self.diagnostic_client({'filePath':'secret/path','data':'secret',
            'chunkSize':4,'totalSize':10,'isLast':False,'offset':0})
        with self.assertRaises(ValueError):
            self.call('folder', **args)
        data = self.call('folder', **args, user_name='demo')
        self.assertEqual(data['status'],'partial')
        self.assertEqual(data['chunk']['totalSize'],10)
        self.assertNotIn('secret', str(data))
        client.opener.open.assert_called_once()
        request = client.opener.open.call_args.args[0]
        self.assertEqual(request.get_method(), 'POST')
        self.assertTrue(request.full_url.endswith('/v1/LhsInstrument/DownloadFolder'))
        self.assertEqual(json.loads(request.data), {'DownloadFileInfo':[dict(
            FolderPath=args['folder_path'], ProtocolName=args['protocol_name'],
            ProtocolStartTime=args['protocol_start_time'], UserName='demo')]})
        self.assertFalse(self.card.path.exists())

    def test_binary_folder_response(self):
        client, args = self.diagnostic_client()
        client.opener.open.side_effect = [io.BytesIO(b'\xffsecret')]
        report = self.call('folder', **args, user_name='demo')
        self.assertEqual(report, dict(interface='DownloadFolder', response_bytes=7,
                                      status='non_json', stage='response'))

    def test_diagnostic_failures_and_limits(self):
        client, args = self.diagnostic_client({'IsSuccess': False,'Message':'secret'},
            {}, {'InfoStr':''}, {'InfoStr':'secret'}, {'InfoStr':'[]'})
        for status in ['failed','missing','empty','non_json','empty']:
            report = self.call('steps', **args)
            self.assertEqual(report['status'],status)
            self.assertNotIn('secret',str(report))
        client.opener.open.side_effect = [TimeoutError(), io.BytesIO(b'x'*4194305)]
        for message in ['超时','4 MiB']:
            with self.assertRaisesRegex(ValueError, message):
                self.call('settings', **args)
        self.call('stop')
        with self.assertRaises(ValueError):
            self.call('steps', **args)
        self.assertEqual(client.opener.open.call_count, 7)

    def test_compact_canvas_summary(self):
        self.seed_existing('Lane3', started=self.today+' 15:37:22', ended=self.today+' 15:43:48', result='ok')
        summary = self.call('list', view='summary')
        self.assertEqual(summary['【成功】Lane3'], self.today[5:]+' 15:37 · 6分26秒')
        self.assertIn('仅显示本地', summary['提示'])
        self.assertEqual(self.call('list', view='json')['total'], 1)
