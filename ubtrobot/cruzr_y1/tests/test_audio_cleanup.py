"""Execute cleanup through adb's remote-shell semantics without audio devices."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch
from test_interaction import worker


class CleanupTests(unittest.TestCase):
    def test_cleanup_uses_stdin_script_and_never_quotes_a_sh_c_program(self):
        for cls,method in ((worker.PcmPlayback,'_remote_stop'),(worker.PcmCapture,'_cleanup')):
            stream=cls()
            with patch.object(worker.subprocess,'run') as run:
                run.return_value.stdout=b''
                getattr(stream,method)()
            args,kwargs=run.call_args
            self.assertEqual([worker.ADB,'-s',worker.SERIAL,'shell','-T','sh','-s'],args[0])
            self.assertTrue(kwargs['check'])
            script=kwargs['input'].decode()
            self.assertTrue(script.startswith('p=$(cat '))
            self.assertIn(stream.PID,script);self.assertIn(stream.PATH,script)
            self.assertIn('case "$p"',script)

    def test_remote_shell_kills_owned_process_but_preserves_unrelated_pid(self):
        real_run=subprocess.run
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            for cls,method in ((worker.PcmPlayback,'_remote_stop'),(worker.PcmCapture,'_cleanup')):
                stream=cls();stream.PID=str(root/'audio.pid');stream.PATH=str(root/'owned-audio')
                # A harmless test process whose argv identifies our stream.
                proc=subprocess.Popen(['/bin/sh','-c','while :; do sleep 1; done',stream.PATH],
                                      stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
                other=subprocess.Popen(['/bin/sh','-c','while :; do sleep 1; done','unrelated-audio'],
                                       stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
                def adb_transport(argv,**kwargs):
                    # adb shell joins argv into a remote-shell command. stdin
                    # remains independent and reaches sh -s unchanged.
                    command=' '.join(argv[argv.index('shell')+1:])
                    command=command.removeprefix('-T ')
                    return real_run(['/bin/sh','-c',command],**kwargs)
                try:
                    with patch.object(worker.subprocess,'run',side_effect=adb_transport):
                        for invalid in ('','not-a-pid'):
                            Path(stream.PID).write_text(invalid);getattr(stream,method)()
                            self.assertIsNone(proc.poll())
                        Path(stream.PID).write_text(str(other.pid));getattr(stream,method)()
                        self.assertIsNone(other.poll())
                        Path(stream.PID).write_text(str(proc.pid))
                        if Path('/proc').is_dir():
                            getattr(stream,method)();proc.wait(timeout=3)
                        else:
                            # macOS has no /proc: emulate its cmdline file for
                            # only the process under test, leaving shell logic.
                            original=worker.adb
                            def local_adb(*args,**kwargs):
                                script=kwargs['input_data'].replace(
                                    b'/proc/$p/cmdline',str(root/'cmdline').encode())
                                return original(*args,**{**kwargs,'input_data':script})
                            (root/'cmdline').write_bytes(stream.PATH.encode())
                            with patch.object(worker,'adb',side_effect=local_adb):getattr(stream,method)()
                            proc.wait(timeout=3)
                    self.assertIsNone(other.poll())
                finally:
                    import signal
                    for child in (proc,other):
                        try:os.killpg(child.pid,signal.SIGTERM)
                        except ProcessLookupError:pass
                        child.wait(timeout=3)
