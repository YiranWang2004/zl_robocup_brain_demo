#!/usr/bin/env python3
"""幂等更新NX shell环境；仅移除可准确识别的自动生成内容。"""
from pathlib import Path
import os
import re
import shutil
import tempfile
import time

START = '# >>> robotcup_combine: ROS 2 环境（部署脚本自动写入）>>>'
END = '# <<< robotcup_combine <<<'
BODY = '''source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=100
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
_rc_wl="${ROBOTCUP_ROOT:-$HOME/robotcup_combine}/scripts/board_configs/cyclonedds_bridge_whitelist_nx.xml"
if [ -f "$_rc_wl" ]; then export CYCLONEDDS_URI="file://$_rc_wl"; fi
unset _rc_wl
'''
BLOCK = START + '\n' + BODY + END + '\n'


def update_text(text, prepend):
    # 老脚本只删除标记，留下BODY；完整匹配才清理，不删用户其他source。
    pattern = re.compile(r'^' + re.escape(START) + r'\n' + re.escape(BODY) + re.escape(END) + r'\n?', re.M)
    text = pattern.sub('', text)
    text = re.sub(r'^' + re.escape(BODY), '', text, flags=re.M)
    # 标记只有在独占一行时移除；保留无法识别的人工编辑内容。
    text = re.sub(r'^' + re.escape(START) + r'\n?', '', text, flags=re.M)
    text = re.sub(r'^' + re.escape(END) + r'\n?', '', text, flags=re.M)
    text = text.strip('\n') + '\n'
    return BLOCK + text if prepend else text + BLOCK


def main():
    for name in ('.bashrc', '.profile'):
        path = Path.home() / name
        if path.is_symlink():
            raise RuntimeError('shell配置是符号链接，请人工确认：' + str(path))
        old = path.read_text() if path.exists() else ''
        new = update_text(old, name == '.bashrc')
        if old == new:
            print('[ OK ] ' + name + ' ROS环境已一致')
            continue
        if path.exists():
            backup = path.with_name(name + '.robotcup-backup-' + str(time.time_ns()))
            shutil.copy2(path, backup)
            print('[INFO] shell备份：' + str(backup))
        fd, tmp = tempfile.mkstemp(prefix=name + '.robotcup-', dir=path.parent)
        try:
            with os.fdopen(fd, 'w') as f:
                f.write(new)
            os.chmod(tmp, path.stat().st_mode & 0o777 if path.exists() else 0o644)
            os.replace(tmp, path)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)
        print('[ OK ] ' + name + ' ROS环境已更新')


if __name__ == '__main__':
    main()
