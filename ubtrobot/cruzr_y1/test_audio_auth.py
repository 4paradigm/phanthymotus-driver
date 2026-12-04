"""HTTP auth rejects requests before ADB, validates shape and correlates replies."""
import importlib.util
import json
from pathlib import Path
import tempfile
import threading
import unittest
from urllib.request import Request,urlopen
from urllib.error import HTTPError
from unittest.mock import patch

spec=importlib.util.spec_from_file_location('audio_auth_worker',Path(__file__).parent/'deploy/android_worker.py')
worker=importlib.util.module_from_spec(spec);spec.loader.exec_module(worker)


class AudioAuthTests(unittest.TestCase):
    def setUp(self):
        self.server=worker.ThreadingHTTPServer(('127.0.0.1',0),worker.Handler)
        self.server.auth_token='b'*64
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()

    def tearDown(self):
        self.server.shutdown();self.server.server_close();self.thread.join(2)

    def post(self,body,token=None):
        req=Request('http://127.0.0.1:'+str(self.server.server_port)+'/rpc',data=json.dumps(body).encode(),
                    headers={'Content-Type':'application/json',**({'Authorization':'Bearer '+token} if token else {})})
        try:
            with urlopen(req,timeout=2) as r:return r.status,json.load(r)
        except HTTPError as exc:return exc.code,json.load(exc)

    def request(self):return {'jsonrpc':'2.0','id':'a'*32,'method':'mic.start','params':{'session':'c'*32}}

    def test_unauthenticated_and_wrong_credentials_never_dispatch_or_log_token(self):
        with patch.object(worker,'dispatch') as dispatch,patch('builtins.print') as log:
            for token in (None,'wrong'):
                self.assertEqual(401,self.post(self.request(),token)[0])
            dispatch.assert_not_called()
            self.assertNotIn('b'*64,str(log.call_args_list))
            self.assertNotIn('wrong',str(log.call_args_list))

    def test_authorized_requests_have_exact_shape_and_correlated_reply(self):
        with patch.object(worker,'dispatch',return_value={'state':'running'}) as dispatch:
            req=self.request();status,out=self.post(req,'b'*64)
            self.assertEqual(200,status);self.assertEqual(req['id'],out['id'])
            dispatch.assert_called_once_with('mic.start',{'session':'c'*32})
            dispatch.reset_mock()
            for invalid in ([],{**req,'id':None},{**req,'params':[]},{**req,'method':'shell'},
                            {**req,'params':{'session':'c'*32,'command':'anything'}},{**req,'jsonrpc':'1.0'}):
                self.assertEqual(400,self.post(invalid,'b'*64)[0])
            dispatch.assert_not_called()

    def test_client_authenticates_and_rejects_mismatched_response_id(self):
        from interaction import android_call
        with tempfile.TemporaryDirectory() as folder:
            token=Path(folder)/'audio.token';token.write_text('b'*64);token.chmod(0o600)
            class Response:
                def __enter__(self):return self
                def __exit__(self,*args):pass
                def read(self,*args):return json.dumps({'jsonrpc':'2.0','id':'wrong','result':{}}).encode()
            with patch.dict('os.environ',{'CRUZR_Y1_AUDIO_TOKEN_FILE':str(token)}),patch('interaction.urlopen',return_value=Response()) as open:
                with self.assertRaisesRegex(RuntimeError,'response_id_mismatch'):android_call('mic.pull',session='c'*32)
                req=open.call_args.args[0]
                self.assertEqual('Bearer '+'b'*64,req.get_header('Authorization'))
                self.assertEqual(32,len(json.loads(req.data)['id']))
                token.chmod(0o644)
                with self.assertRaisesRegex(RuntimeError,'0600'):android_call('mic.pull',session='c'*32)
            with self.assertRaises(RuntimeError):worker.read_token(token)
