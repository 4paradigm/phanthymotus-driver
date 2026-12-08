"""Exercise the reader's import contract without ROS or hardware."""
import os
import sys
import types
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent


class ReaderStartup(unittest.TestCase):
    def test_reader_calls_shared_dds_setup(self):
        import inspect
        import q1_dds
        import joints_dual
        self.assertTrue(callable(getattr(q1_dds, 'configure_robot_dds', None)))
        self.assertIn('configure_robot_dds', inspect.getsource(joints_dual.read_dual))

    def test_configure_helper_sets_profiles_with_stubbed_ament(self):
        import q1_dds
        share = types.ModuleType('ament_index_python.packages')
        share.get_package_share_directory = lambda name: '/stub/' + name
        ament = types.ModuleType('ament_index_python')
        ament.packages = share
        saved = {k: os.environ.get(k) for k in
                 ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE')}
        sys.modules['ament_index_python'] = ament
        sys.modules['ament_index_python.packages'] = share
        try:
            q1_dds.configure_robot_dds()
            self.assertTrue(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'].endswith(
                'aimdk_msgs/config/fastdds_profiles.xml'))
            self.assertTrue(os.environ['FASTDDS_DEFAULT_PROFILES_FILE'].endswith(
                'aimdk_msgs/config/fastdds_profiles.xml'))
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
