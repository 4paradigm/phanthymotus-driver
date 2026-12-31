"""Y1 MCP is a host-local transport; shared runtime callers keep their default."""
import unittest
import json
import shlex
from pathlib import Path
from contextlib import ExitStack
from unittest.mock import Mock,patch
from common import vendor_runtime as runtime


class MCPBindingTests(unittest.TestCase):
    def test_final_image_copies_all_y1_runtime_modules(self):
        root = Path(__file__).resolve().parents[1]
        # The calibration CLI runs on archived logs outside the driver image.
        required = {p.name for p in root.glob('*.py')} - {'calibrate_loco.py'}
        copied = set()
        dockerfile = (root / 'Dockerfile').read_text().replace('\\\n', ' ')
        for line in dockerfile.splitlines():
            fields = line.split(None, 1)
            if not fields:
                continue
            if fields[0].upper() == 'FROM':
                copied.clear()
            elif fields[0].upper() == 'COPY':
                _, *sources, destination = shlex.split(line)
                if destination == '/work/' and not any(s.startswith('--from=') for s in sources):
                    copied.update(sources)
        missing = sorted(required - copied)
        self.assertFalse(missing, f'Missing from final /work/ COPY: {missing}')

    def test_container_entrypoint_replaces_setup_shell_with_driver(self):
        dockerfile=(Path(__file__).resolve().parents[1] / 'Dockerfile').read_text()
        commands=[line[4:] for line in dockerfile.splitlines() if line.startswith('CMD ')]
        self.assertEqual(1,len(commands))
        entrypoint=json.loads(commands[0])
        self.assertEqual(['/bin/bash','-c'],entrypoint[:2])
        tokens=shlex.split(entrypoint[2])
        self.assertEqual(['&&','exec','python3','/work/main.py'],tokens[-4:])

    def test_runtime_honors_explicit_listener_without_changing_legacy_default(self):
        for options,expected in (({'listen_host':'127.0.0.1'},'127.0.0.1'),({},'')):
            with self.subTest(options=options),ExitStack() as stack:
                config={'mcp_port':15751,'ros':{}}
                stack.enter_context(patch.object(runtime,'load_config',return_value=config))
                stack.enter_context(patch.object(runtime,'resolve_namespace',return_value='test'))
                stack.enter_context(patch.object(runtime,'configure_cyclonedds',return_value='lo'))
                ros=stack.enter_context(patch.object(runtime,'DualDomainROS2'))
                bundle=stack.enter_context(patch.object(runtime,'DriverBundle'))
                registration=stack.enter_context(patch.object(runtime,'start_registration'))
                server=stack.enter_context(patch.object(runtime,'ThreadingHTTPServer'))
                stack.enter_context(patch.object(runtime.signal,'signal'))
                runtime.run_driver(__file__,'test-driver','test',lambda *args:[],**options)
                self.assertEqual((expected,15751),server.call_args.args[0])
                server.return_value.serve_forever.assert_called_once()
                registration.assert_called_once_with(15751,config,'test-driver',refresh_event=None)
                bundle.return_value.stop_all.assert_called_once()
                ros.return_value.shutdown.assert_called_once()

    def test_y1_entrypoint_always_selects_literal_loopback(self):
        import main
        with patch.object(main,'ReaderProcess'),patch.object(main,'load_config',return_value={}), \
             patch.object(main,'run_driver') as run:
            main.main()
        self.assertEqual('127.0.0.1',run.call_args.kwargs['listen_host'])
