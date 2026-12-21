"""Shared G1 workbench asset-reference regressions; no SDK/ROS dependencies."""
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from common.skill_workbench.service import ASSET_SCHEMA, TeachingPlugin


class AssetReferenceTest(unittest.TestCase):
    def test_plain_id_and_json_filename_preview_the_same_g1_asset(self):
        with tempfile.TemporaryDirectory() as folder:
            ident = 'a' * 32
            recording = {'filename': 'g1-recording.jsonl', 'sha256': 'verified', 'binding': {}}
            adapter = SimpleNamespace(title='G1', inspect=Mock(return_value=recording),
                play=Mock(side_effect=lambda *args: {'executed': False, 'preview_id': 'fresh'}))
            service = TeachingPlugin(adapter, folder, 'g1_teaching')
            asset = {'schema': ASSET_SCHEMA, 'id': ident, 'adapter': 'g1_teaching', 'recording': recording}
            (Path(folder)/(ident+'.json')).write_text(json.dumps(asset))
            for value in (ident, ident+'.json', ' '+ident+'.json\n'):
                args = {'asset_id': value}
                result = service.dispatch('preview', args)
                self.assertEqual(result['asset_id'], ident)
                self.assertEqual(result['execution_arguments']['asset_id'], ident)
                self.assertEqual(args['asset_id'], value)
                self.assertFalse(result['executed'])

    def test_non_basename_asset_references_are_rejected_without_adapter_access(self):
        with tempfile.TemporaryDirectory() as folder:
            adapter = SimpleNamespace(title='G1', inspect=Mock())
            service = TeachingPlugin(adapter, folder, 'g1_teaching')
            ident = 'a' * 32
            for value in ('../'+ident+'.json', '/tmp/'+ident+'.json', ident+'.json.extra',
                          ident.upper(), 'taught-'+ident, '1', None):
                with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'invalid_teaching_asset_id'):
                    service._read_asset(value)
            adapter.inspect.assert_not_called()


if __name__ == '__main__':
    unittest.main()
