#!/usr/bin/env python3
"""校验源码和精简布局，不连接机器人。"""
import ast
import hashlib
import json
from pathlib import Path
import subprocess
ROOT=Path(__file__).resolve().parents[1]
rows=json.loads((ROOT/'scripts/source_manifest.json').read_text())
for row in rows:
    p=ROOT/row['target']
    assert p.is_file() and hashlib.sha256(p.read_bytes()).hexdigest()==row['sha256'],row['target']
assert {p.name for p in (ROOT/'src').iterdir()}=={'brain','vision','interface'}
assert not (ROOT/'referee_ui').exists() and not (ROOT/'robocup_demo').exists()
s=(ROOT/'scripts/joint_test/nx_ctl.sh').read_text()
assert '$COMBINE_ROOT/robocup_demo' not in s
assert '$COMBINE_ROOT/referee_ui' not in s
assert 'ros2 launch brain game_controller.launch.py' in s
assert '$COMBINE_ROOT/scripts/pose_reporter.py' in s
assert "package='brain'" in (ROOT/'src/brain/launch/game_controller.launch.py').read_text()
assert 'add_executable(game_controller_node' in (ROOT/'src/brain/CMakeLists.txt').read_text()
for folder in ['src','scripts']:
    for p in (ROOT/folder).rglob('*.py'):ast.parse(p.read_text(),filename=str(p))
for p in [ROOT/'build.sh',ROOT/'build_no_cuda.sh',*(ROOT/'scripts').rglob('*.sh')]:
    subprocess.run(['bash','-n',str(p)],check=True)
print(f'通过：{len(rows)}项文件指纹、目录、裁判启动入口和语法检查；不代表实机验收。')
