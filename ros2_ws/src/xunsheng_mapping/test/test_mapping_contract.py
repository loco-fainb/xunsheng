from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]


class TestMappingContract(unittest.TestCase):
    def test_mapping_launch_does_not_load_reference_map_or_target(self):
        launch = (ROOT / 'launch' / 'online_acoustic_mapping.launch.py').read_text()
        self.assertIn("'odom_source': 'robot_wheels'", launch)
        self.assertIn("'enable_lidar': 'false'", launch)
        self.assertIn("'enable_acoustic_echo': 'true'", launch)
        self.assertNotIn('existing_map', launch)
        self.assertNotIn('source_truth', launch)
        self.assertNotIn('observation_node', launch)

    def test_slam_and_navigation_consume_echo_ranges_only(self):
        import yaml

        config = yaml.safe_load((ROOT / 'config' / 'mapping_params.yaml').read_text())
        self.assertEqual(
            config['slam_toolbox']['ros__parameters']['scan_topic'],
            '/acoustic_echo_scan',
        )
        self.assertNotIn('yaml_filename', config.get('map_server', {}).get(
            'map_server', {}).get('ros__parameters', {}))
        for section in ('local_costmap', 'global_costmap'):
            params = config[section][section]['ros__parameters']
            self.assertEqual(params['obstacle_layer']['scan']['topic'],
                             '/acoustic_echo_scan')
        self.assertTrue(config['global_costmap']['global_costmap']
                        ['ros__parameters']['track_unknown_space'])
        self.assertEqual(config['planner_server']['ros__parameters']
                         ['GridBased']['allow_unknown'], True)

    def test_xacro_echo_sensor_is_separate_and_optional(self):
        xacro = (ROOT.parent / 'xunsheng_robot' / 'urdf' / 'plugins.xacro').read_text()
        self.assertIn('enable_acoustic_echo', xacro)
        self.assertIn('active_acoustic_echo', xacro)
        self.assertIn('<topic>acoustic_echo_scan</topic>', xacro)

    def test_active_seeker_consumes_estimates_not_source_truth(self):
        launch = (ROOT / 'launch' / 'active_acoustic_search.launch.py').read_text()
        seeker = (ROOT / 'xunsheng_mapping' / 'active_seeker.py').read_text()
        self.assertIn("'/acoustic/observation'", seeker)
        self.assertIn("'/map'", seeker)
        self.assertNotIn("'/sound_source/truth'", seeker)
        self.assertIn("'enable_frontier_explorer': 'false'", launch)
        self.assertIn("'propagation_map'", launch)


if __name__ == '__main__':
    unittest.main()
