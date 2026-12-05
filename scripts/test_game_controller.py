#!/usr/bin/env python3
"""本机协议测试；可加 --receiver 编译后的接收节点，验证回环UDP到ROS，不连接机器人。"""
import argparse
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import tempfile
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--receiver', type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix='z01_gc_test_') as tmp:
        tmp = Path(tmp)
        subprocess.run(['g++', '-std=c++17', '-Wno-unknown-pragmas', '-I', str(root/'src/brain/include'),
                        str(root/'src/brain/test/test_gc_protocol.cpp'), '-o', str(tmp/'test')], check=True)
        subprocess.run([str(tmp/'test'), str(tmp)], check=True)
        # 使用独立Python结构解析器核对线上状态回传的字节序和单位。
        status = struct.unpack('<4sBBBB6f', (tmp/'v4.bin').read_bytes())
        assert status[:5] == (b'RGrt', 4, 2, 29, 1)
        assert status[5:] == (1250., -500., .75, -1., 450., -200.)
        if not args.receiver:
            print('v4独立解码通过；未指定--receiver，跳过ROS集成测试。')
            return
        # 不继承现场DDS网卡配置，也不使用比赛域。
        os.environ.update(ROS_DOMAIN_ID='187', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
        os.environ.pop('CYCLONEDDS_URI', None)
        import rclpy
        from game_controller_interface.msg import GameControlData
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(('127.0.0.1', 0))
            port = probe.getsockname()[1]
        received = []
        rclpy.init()
        node = rclpy.create_node('gc_compat_test')
        subscription = node.create_subscription(GameControlData, '/soccer/game_controller', received.append, 10)
        log = open(tmp/'receiver.log', 'w')
        process = subprocess.Popen([str(args.receiver.resolve()), '--ros-args', '-p', f'port:={port}',
                                    '-p', 'enable_ip_white_list:=true', '-p', "ip_white_list:=['127.0.0.1']"],
                                   stdout=log, stderr=subprocess.STDOUT)
        def spin(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.05)
        def send_until(payload, version):
            start = len(received)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                for _ in range(40):
                    sender.sendto(payload, ('127.0.0.1', port))
                    spin(.1)
                    if len(received) > start:
                        assert received[-1].version == version
                        return received[-1]
            raise AssertionError('UDP到ROS超时')
        try:
            spin(1.)
            assert process.poll() is None, (tmp/'receiver.log').read_text()
            v20 = (tmp/'v20.bin').read_bytes()
            msg = send_until(v20, 20)
            assert msg.source_ip == '127.0.0.1' and msg.signed_secs_remaining == -2
            assert msg.teams[0].message_budget == 60000 and msg.teams[1].team_number == 30
            for state in range(5):
                packet = bytearray(v20); packet[10] = state
                msg = send_until(packet, 20); assert msg.state == state
            packet = bytearray(v20); packet[8] = 1; packet[11] = 1
            msg = send_until(packet, 20); assert msg.stopped and msg.set_play == 1
            send_until((tmp/'v12.bin').read_bytes(), 12)
            spin(.2); count = len(received)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                for bad in [v20[:-1], v20+b'x', v20+b'x'*3000, b'RGTD'+v20[4:]]:
                    sender.sendto(bad, ('127.0.0.1', port))
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                sender.bind(('127.0.0.2', 0))
                sender.sendto(v20, ('127.0.0.1', port))
            spin(.4); assert len(received) == count
            print('ROS回环集成通过：v12/v20、五种主状态、STOP、任意球、非法包和IP白名单。')
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill(); process.wait(); raise AssertionError('接收节点未正常停止')
            log.close()
            node.destroy_subscription(subscription)
            node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
