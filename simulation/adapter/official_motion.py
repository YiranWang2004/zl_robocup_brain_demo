#!/usr/bin/env python3
"""Run the installed Z01 policy and odometry cores behind the local simulator IPC."""
from dataclasses import replace
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as Message

from motor_transport import MotorTransport, MotorTarget, SimNode, create_external, params


def provide_module(name, **members):
    module = ModuleType(name)
    vars(module).update(members)
    sys.modules[name] = module
    return module


def provide_messages(package, **messages):
    parent = sys.modules.get(package) or provide_module(package)
    parent.msg = provide_module(package + ".msg", **messages)


def vector(x=0.0, y=0.0, z=0.0):
    return Message(x=x, y=y, z=z)


def configure_imports(runtime):
    install = runtime / "install"
    for name in ("robot_rl_manager", "robot_odometry", "robot_external", "robot_audio"):
        paths = list((install / name / "lib").glob("python*/site-packages"))
        if len(paths) != 1:
            raise RuntimeError(f"cannot find the installed {name} Python package in {install}")
        sys.path.insert(0, str(paths[0]))

    class JointCommands:
        TYPE_ZERO_MOMENT = 1
        TYPE_DAMPING = 2
        TYPE_PREPARE = 3
        TYPE_RUN = 4
        TYPE_EXTERNAL = 5
        TYPE_RUN_LOW = 6

        def __init__(self):
            self.commands = []
            self.header = Message(stamp=0)

    def joint_command():
        return Message(position=0., velocity=0., effort=0., kp=0., kd=0., enable=False)

    # Load the vendor node components with deterministic transport and message
    # shims. The simulator drives their timers with MuJoCo time instead of DDS.
    rclpy = provide_module("rclpy")
    provide_module("rclpy.node", Node=SimNode)
    provide_module("rclpy.clock", Clock=lambda **_kwargs: None, ClockType=Message(STEADY_TIME=1))
    qos_reliability = Message(BEST_EFFORT=1, RELIABLE=2)
    qos_durability = Message(VOLATILE=1)
    rclpy.qos = provide_module("rclpy.qos", QoSProfile=Message, ReliabilityPolicy=qos_reliability,
                               DurabilityPolicy=qos_durability, QoSReliabilityPolicy=qos_reliability,
                               QoSDurabilityPolicy=qos_durability, QoSHistoryPolicy=Message(KEEP_LAST=1))
    provide_module("cv_bridge", CvBridge=Message)
    provide_module("robot_audio.audio_client", AudioClient=Message)
    provide_messages("geometry_msgs", Point=vector, Vector3=vector,
                     Twist=lambda: Message(linear=vector(), angular=vector()))
    provide_messages("robot_interfaces", JointStates=Message, JointCommand=joint_command,
                     JointCommands=JointCommands, HeadControl=Message, Ball=Message,
                     FollowControl=Message, RlModelList=Message, RlModelInfo=Message,
                     RobotIntent=Message, RobotState=Message, RlManagerStatus=Message)
    provide_module("robot_interfaces.srv", ListRlModels=Message, LoadRlModel=Message, SwitchRlModel=Message)
    provide_messages("sensor_msgs", Image=Message)
    provide_messages("std_msgs", Empty=Message, String=Message)
    index = ModuleType("ament_index_python")
    packages = ModuleType("ament_index_python.packages")
    packages.PackageNotFoundError = FileNotFoundError
    packages.get_package_share_directory = lambda name: str(install / name / "share" / name)
    index.packages = packages
    sys.modules[index.__name__] = index
    sys.modules[packages.__name__] = packages


class Motion:
    def __init__(self, models, joints, motor_library):
        from robot_odometry.v27_core.velocity_predictor import load_velocity_predictor
        from robot_odometry.v27_core.velocity_runtime import VelocityEstimator
        from robot_rl_manager.joint_command_builder import load_joint_configs
        from robot_rl_manager.model_registry import ModelRegistry
        from robot_rl_manager.policy.factory import create_policy_adapter, create_policy_backend
        from robot_rl_manager.policy.imu import PolicyImu
        from robot_rl_manager.policy.runtime import PolicyRuntime
        from robot_rl_manager.rl_manager_node import OutputSmoother
        from robot_interfaces.msg import JointCommands

        self.imu_type = PolicyImu
        self.command_type = JointCommands
        self.joints = joints
        source = json.loads((models / "source.json").read_text())
        runtime = Path(source["runtime"])
        runtime_config = runtime / "config/humanoid"
        joint_configs = load_joint_configs(str(runtime_config / "robot_joints_sim.yaml"))
        self.joint_names = [joint.name for joint in joint_configs]
        registry = ModelRegistry(str(runtime_config / "rl_models.yaml"), "z01_pa_walk",
                                 str(runtime_config / "default_prepare.yaml"))
        self.policies = {}
        self.infos = {}
        for name in ("z01_pa_walk", "t4_kicking", "z01_amp_recovery"):
            info = registry.get(name)
            backend = create_policy_backend(info.policy_backend)
            backend.configure_runtime_options({"intra_op_num_threads": 1})
            policy = PolicyRuntime(joint_configs, backend, create_policy_adapter(info.policy_adapter))
            policy.load(replace(info, file=str(models / Path(info.file).name)))
            self.policies[name] = policy
            self.infos[name] = info
        self.external = create_external(runtime)
        self.smoother = OutputSmoother()
        self.last_commands = None
        self.active_name = None
        self.reference = self.targets(self.policies["z01_pa_walk"].build_model_profile_commands("run"))
        bringup = runtime / "install/robot_bringup/share/robot_bringup/config"
        inference = params(bringup / "rl_manager_params.yaml")["inference_frequency_hz"]
        self.period_ns = round(1e9 / inference)
        self.motor = MotorTransport(motor_library, runtime, joints)
        if self.period_ns % self.motor.period_ns:
            self.motor.close()
            raise RuntimeError("motor control period must divide the Z01 policy period")
        predict, contract, metadata, normalized = load_velocity_predictor(models / "v27.onnx")
        self.odometry_joints = contract.joint_names
        self.odom = VelocityEstimator(contract, metadata["mean"], metadata["std"], predict,
                                      normalized_input=normalized)

    def targets(self, frame):
        commands = {command.joint_name: command for command in frame.commands}
        return [MotorTarget.from_command(commands[name]).values() for name in self.joints]

    def infer(self, policy, request, feedback):
        state = dict(zip(self.joints, feedback, strict=True))
        joints = Message(states=[
            Message(joint_name=name, position=state[name].position if name in state else 0.,
                    velocity=state[name].velocity if name in state else 0.)
            for name in self.joint_names
        ])
        imu = self.imu_type(request["euler"], request["quat"], request["gyro"], [0., 0., 0.])
        vx, vy, wz = request["command"]
        ball = None
        if request["ball_stamp_ns"] >= 0:
            sec, nanosec = divmod(request["ball_stamp_ns"], 1_000_000_000)
            ball = Message(x=request["ball"][0], y=request["ball"][1],
                           confidence=request["ball_confidence"],
                           header=Message(stamp=Message(sec=sec, nanosec=nanosec)))
        goal = request["goal"]
        normal = request["normal"]
        return policy.infer_commands(
            Message(linear=vector(vx, vy), angular=vector(z=wz)), joints, policy_imu=imu, ball=ball,
            target_destination=vector(*goal) if goal is not None else None,
            goal_normal=vector(*normal) if normal is not None else None, now_sec=request["time"],
        )

    def dispatch(self, request):
        policy_name = request["policy"]
        time_ns = round(request["time"] * 1e9)
        if request["mode"] == "odometry":
            q = dict(zip(self.joints, request["q"], strict=True))
            dq = dict(zip(self.joints, request["dq"], strict=True))
            w, x, y, z = request["quat"]
            output = self.odom.update(time_ns, {
                "joint_position": [q[name] for name in self.odometry_joints],
                "joint_velocity": [dq[name] for name in self.odometry_joints],
                "orientation_quat": (x, y, z, w),
                "gyro": request["gyro"],
            }, policy=policy_name, active=request["active"])
            return {"status": output.status, "position": output.position_xy.tolist(),
                    "orientation": output.orientation_xyzw.tolist()}

        policy = self.policies[policy_name]
        info = self.infos[policy_name]
        state = request["state"]
        damping = request["damping"]
        run = request["run"]
        series = run and info.ankle_in_series
        feedback = self.motor.feedback(request["q"], request["dq"], series)
        self.external._handle_hardware_states(Message(states=[
            Message(joint_name=name, position=value.position)
            for name, value in zip(self.joints, feedback, strict=True)
        ]))
        external = self.external.advance(time_ns)
        if request["head"] is not None:
            yaw, pitch, relative = request["head"]
            self.external._handle_head_control(Message(yaw=yaw, pitch=pitch, is_relative=bool(relative)))

        if damping:
            frame = policy.build_damping_commands()
            self.active_name = None
            self.smoother = type(self.smoother)()
        elif not run:
            frame = self.policies["z01_pa_walk"].build_model_profile_commands("run")
            if state != 6:
                self.active_name = None
        else:
            if request["reset"]:
                policy.reset()
            if state == 6 and policy_name != self.active_name:
                if self.last_commands is not None and self.active_name is not None:
                    self.smoother.start_transition(self.last_commands, info.transition_frames)
                self.active_name = policy_name
                frame = policy.build_model_profile_commands("run")
            else:
                if state != 6:
                    self.active_name = None
                frame = self.infer(policy, request, feedback)

        frame.ankle_in_series = series
        if run and state == 6 and info.command_type == "run_low":
            frame.type = self.command_type.TYPE_RUN_LOW
        if not damping:
            self.smoother.filter(frame)
        self.last_commands = frame
        initial = self.motor.command(frame, state, external)
        previous = initial
        steps = []
        for offset in range(self.motor.period_ns, self.period_ns, self.motor.period_ns):
            external = self.external.advance(time_ns + offset)
            if external is None:
                continue
            current = self.motor.command(frame, state, external)
            changes = [[i, *target] for i, target in enumerate(current) if target != previous[i]]
            if changes:
                steps.append([offset / 1e9, changes])
            previous = current
        return {"targets": initial, "steps": steps, "ended": run and policy.is_motion_end()}


def main():
    sys.dont_write_bytecode = True
    protocol = sys.stdout
    sys.stdout = sys.stderr
    models = Path(sys.argv[1])
    source = json.loads((models / "source.json").read_text())
    configure_imports(Path(source["runtime"]))
    joints = json.loads(sys.stdin.readline())
    motion = Motion(models, joints, Path(sys.argv[2]))

    def reply(data):
        print(json.dumps(data, allow_nan=False, separators=(",", ":")), file=protocol, flush=True)

    try:
        reply({"reference": motion.reference})
        for line in sys.stdin:
            reply(motion.dispatch(json.loads(line)))
    finally:
        motion.motor.close()


if __name__ == "__main__":
    main()
