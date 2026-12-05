"""离线验证真实启动参数合成，不启动 ROS 节点或连接机器人。"""
import importlib.util
import io
import os
import tempfile
from contextlib import redirect_stdout
from pathlib import Path
import unittest
from unittest.mock import patch
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions

BRAIN = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('brain_launch', BRAIN / 'launch/launch.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def parameters(profile):
    context = LaunchContext()
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument) and entity.default_value is not None:
            context.launch_configurations[entity.name] = perform_substitutions(context, entity.default_value)
    context.launch_configurations['speed_profile'] = profile
    with patch.object(module, 'Node', side_effect=lambda **kwargs: kwargs), redirect_stdout(io.StringIO()):
        return module.handle_configuration(context)[0]['parameters'][-1]


class ProfileTest(unittest.TestCase):
    def test_high(self):
        values = parameters('high')
        self.assertIs(values['strategy.assist_fast_return'], True)
        self.assertEqual(values['strategy.assist_fast_vx_limit'], 2.2)
        self.assertEqual(values['robot.vx_limit'], 2.2)

    def test_standard(self):
        values = parameters('standard')
        self.assertIs(values['strategy.assist_fast_return'], False)
        self.assertEqual(values['robot.vx_limit'], 1.2)
        # 旧 XML 上限仍为 1.0；新上限仅在 fast_return 分支中使用。
        import xml.etree.ElementTree as ET
        tree = ET.parse(BRAIN / 'behavior_trees/subtrees/subtree_striker_play.xml')
        self.assertEqual(float(tree.find('.//Assist').attrib['vx_limit']), 1.0)

    def test_config_preserves_original_default(self):
        self.assertNotIn('strategy.assist_fast_return', parameters('config'))
        for filename in ('config.yaml', 'config_low_speed.yaml'):
            values = yaml.safe_load((BRAIN / 'config' / filename).read_text())['brain_node']['ros__parameters']
            self.assertIs(values['strategy']['assist_fast_return'], False)


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='assist_profile_') as log_dir, patch.dict(os.environ, {'ROS_LOG_DIR': log_dir}):
        unittest.main()
