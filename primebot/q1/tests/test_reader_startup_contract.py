"""Exercise the ROS 2 reader's wired-profile contract without hardware."""
import os
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

HERE = Path(__file__).resolve().parent.parent


class ReaderStartup(unittest.TestCase):
    def test_reader_calls_shared_dds_setup(self):
        import inspect
        import joints_reader
        self.assertIn('vendor_node', inspect.getsource(joints_reader.read_ros2))
        self.assertIn('with vendor_node(', inspect.getsource(joints_reader.read_ros2))

    def test_configure_helper_sets_profiles_with_stubbed_ament(self):
        import sdk_network
        share = types.ModuleType('ament_index_python.packages')
        share.get_package_share_directory = lambda name: '/stub/' + name
        ament = types.ModuleType('ament_index_python')
        ament.packages = share
        saved = {k: os.environ.get(k) for k in
                 ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE')}
        sys.modules['ament_index_python'] = ament
        sys.modules['ament_index_python.packages'] = share
        try:
            with sdk_network.configure_robot_dds() as profile:
                self.assertTrue(profile.endswith('aimdk_msgs/config/fastdds_profiles.xml'))
                self.assertEqual(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'], profile)
                self.assertEqual(os.environ['FASTDDS_DEFAULT_PROFILES_FILE'], profile)
        finally:
            for key, value in saved.items():
                if value is None:
                    os.environ.pop(key, None)
                else:
                    os.environ[key] = value
            sys.modules.pop('ament_index_python.packages', None)
            sys.modules.pop('ament_index_python', None)


    def test_robot_ip_selects_generated_direct_link_profile(self):
        import sdk_network
        import sdk_network
        share = types.ModuleType('ament_index_python.packages')
        share.get_package_share_directory = lambda name: '/stub/' + name
        ament = types.ModuleType('ament_index_python')
        ament.packages = share
        saved = {k: os.environ.get(k) for k in
                 ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                  'Q1_FASTDDS_PROFILE', 'Q1_ROBOT_IP')}
        sys.modules['ament_index_python'] = ament
        sys.modules['ament_index_python.packages'] = share
        os.environ.pop('Q1_FASTDDS_PROFILE', None)
        os.environ['Q1_ROBOT_IP'] = '10.1.1.100'
        try:
            with patch.object(sdk_network, 'wired_endpoint', return_value=('eth9', '10.1.1.99')), \
                 patch.object(sdk_network, 'write_wired_profile',
                              side_effect=lambda default, local, output: Path(output).write_text('wired')):
                with sdk_network.configure_robot_dds() as profile:
                    self.assertIn('q1-dds-', profile)
                    self.assertEqual(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'], profile)
        finally:
            for key, value in saved.items():
                if value is None:
                    os.environ.pop(key, None)
                else:
                    os.environ[key] = value
            sys.modules.pop('ament_index_python.packages', None)
            sys.modules.pop('ament_index_python', None)


if __name__ == '__main__':
    unittest.main()
