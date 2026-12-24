"""Low-force configuration boundaries; no hardware connections."""
import copy
import unittest
from unittest.mock import Mock

import test_franka_observe as fixtures
from franka.fr3.pick_place.execution import parameters


class ForceTenTests(unittest.TestCase):
    def test_visual_config_and_executor_accept_ten_and_preserve_other_values(self):
        card = fixtures.ObserveTests().dual_plugin()
        original = copy.deepcopy(card.config)
        schema = card.get_tools()[0]['configSchema']['properties']['force_n']
        self.assertEqual((schema['minimum'], schema['maximum']), (10, 70))
        for force in (10, 20, 30, 70):
            result = card.dispatch('config', {'force_n': force})
            self.assertTrue(result['ok'], result)
            self.assertEqual(parameters(card.config)['force_n'], force)
            self.assertEqual({k: v for k, v in card.config.items() if k != 'force_n'},
                             {k: v for k, v in original.items() if k != 'force_n'})
        card.manager = Mock()
        for force in (9, 9.99, 71, False, float('nan'), float('inf')):
            self.assertEqual(card.dispatch('config', {'force_n': force})['code'], 'INVALID_CONFIG')
            with self.assertRaises(ValueError):
                parameters({**card.config, 'force_n': force})
        card.manager.acquire.assert_not_called()


if __name__ == '__main__':
    unittest.main()
