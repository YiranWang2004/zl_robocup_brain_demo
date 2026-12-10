"""Transport adapters for the motor-control components shipped with zl_robot."""

import ctypes as c
import subprocess
from types import SimpleNamespace as Message

import yaml


class MotorTarget(c.Structure):
    _fields_ = [(name, c.c_float) for name in ("position", "velocity", "effort", "kp", "kd")]
    _fields_.append(("enable", c.c_bool))

    @classmethod
    def from_command(cls, command):
        return cls(command.position, command.velocity, command.effort,
                   command.kp, command.kd, command.enable)

    def values(self):
        if not self.enable:
            return [0.] * 5
        return [self.position, self.velocity, self.effort, self.kp, self.kd]


class MotorState(c.Structure):
    _fields_ = [("position", c.c_float), ("velocity", c.c_float)]


def params(path):
    return yaml.safe_load(path.read_text())["/**"]["ros__parameters"]


class MotorTransport:
    def __init__(self, executable, runtime, joints):
        self.joints = joints
        self.targets = MotorTarget * len(joints)
        self.states = MotorState * len(joints)
        config = runtime / "config/humanoid/robot_joints_sim.yaml"
        bringup = runtime / "install/robot_bringup/share/robot_bringup/config"
        control = params(bringup / "control_params.yaml")
        ankle_mode = {"off": 0, "torque": 1, "hybrid": 2}[control["ankle_ff_mode"]]
        self.period_ns = round(1e9 / control["control_frequency_hz"])
        self.process = subprocess.Popen(
            [executable, config, str(ankle_mode), str(control["ankle_ff_torque_limit"]),
             str(control["ankle_ff_scale"]), *joints],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        )

    def close(self):
        self.process.stdin.close()
        self.process.stdout.close()
        self.process.wait()

    def exchange(self, header, source, reply, head=b""):
        self.process.stdin.write(bytes(header) + bytes(source) + head)
        self.process.stdin.flush()
        response = self.process.stdout.read(c.sizeof(reply))
        if len(response) != c.sizeof(reply):
            raise RuntimeError("official motor controller disconnected; see worker stderr")
        return reply.from_buffer_copy(response)

    def feedback(self, q, dq, series):
        source = self.states(*(MotorState(x, v) for x, v in zip(q, dq, strict=True)))
        return self.exchange([ord("F"), 0, 0, series, 0], source, self.states)

    def command(self, frame, state, external):
        by_name = {joint.joint_name: joint for joint in frame.commands}
        source = self.targets(*(MotorTarget.from_command(by_name[n]) for n in self.joints))
        head = b""
        if external is not None:
            by_name = {joint.joint_name: joint for joint in external.commands}
            head = bytes((MotorTarget * 2)(*(MotorTarget.from_command(by_name[n])
                                             for n in ("head_yaw", "head_pitch"))))
        result = self.exchange([ord("C"), state, frame.type, frame.ankle_in_series, bool(head)],
                               source, self.targets, head)
        return [target.values() for target in result]


class SimTimer:
    def __init__(self, clock, seconds, callback):
        self.clock = clock
        self.period = round(seconds * 1e9)
        self.callback = callback
        self.next_tick = None

    def cancel(self):
        self.next_tick = None

    def reset(self):
        self.next_tick = self.clock.now_ns + self.period


class SimNode:
    """The external node's timer, clock and publisher, driven by simulation time."""

    def __init__(self, name):
        self.now_ns = 0
        self.pending = None

    def declare_parameter(self, name, default):
        return self.get_parameter(name)

    def get_parameter(self, name):
        return Message(value=self.parameters[name])

    def create_subscription(self, *_args, **_kwargs):
        return None

    def create_publisher(self, *_args, **_kwargs):
        return Message(publish=self.publish)

    def publish(self, frame):
        self.pending = frame

    def create_timer(self, seconds, callback, **_kwargs):
        self.timer = SimTimer(self, seconds, callback)
        return self.timer

    def get_clock(self):
        return Message(now=lambda: Message(to_msg=lambda: self.now_ns))

    def get_logger(self):
        return Message(info=lambda _message: None)

    def advance(self, time_ns):
        self.pending = None
        while self.timer.next_tick is not None and self.timer.next_tick <= time_ns:
            self.now_ns = self.timer.next_tick
            self.timer.next_tick += self.timer.period
            self.timer.callback()
        self.now_ns = time_ns
        return self.pending


def create_external(runtime):
    from robot_external.external_node import RobotExternalNode

    class ExternalNode(RobotExternalNode):
        parameters = params(runtime / "install/robot_bringup/share/robot_bringup/config/external_params.yaml")

    return ExternalNode()
