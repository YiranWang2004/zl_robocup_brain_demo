#!/usr/bin/env python3
"""Run the installed Z01 policy and odometry cores behind the local simulator IPC."""
from dataclasses import replace
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as Message


def provide_messages(package, **messages):
    # These value objects replace ROS-generated classes only. The vendor
    # runtime, adapters, command builder and estimator execute unchanged.
    parent = ModuleType(package)
    module = ModuleType(package + ".msg")
    vars(module).update(messages)
    parent.msg = module
    sys.modules[package] = parent
    sys.modules[module.__name__] = module


def vector(x=0.0, y=0.0, z=0.0):
    return Message(x=x, y=y, z=z)


def configure_imports(runtime):
    install = runtime / "install"
    for name in ("robot_rl_manager", "robot_odometry"):
        paths = list((install / name / "lib").glob("python*/site-packages"))
        if len(paths) != 1:
            raise RuntimeError(f"cannot find the installed {name} Python package in {install}")
        sys.path.insert(0, str(paths[0]))

    class JointCommands:
        TYPE_PREPARE = 3
        TYPE_RUN = 4

        def __init__(self):
            self.commands = []

    provide_messages("geometry_msgs", Point=vector, Vector3=vector,
                     Twist=lambda: Message(linear=vector(), angular=vector()))
    provide_messages("robot_interfaces", JointStates=Message, JointCommand=Message,
                     JointCommands=JointCommands)
    index = ModuleType("ament_index_python")
    packages = ModuleType("ament_index_python.packages")
    packages.PackageNotFoundError = FileNotFoundError
    packages.get_package_share_directory = lambda name: str(install / name / "share" / name)
    index.packages = packages
    sys.modules[index.__name__] = index
    sys.modules[packages.__name__] = packages


class Motion:
    def __init__(self, models, joints):
        from robot_odometry.v27_core.velocity_predictor import load_velocity_predictor
        from robot_odometry.v27_core.velocity_runtime import VelocityEstimator
        from robot_rl_manager.joint_command_builder import load_joint_configs
        from robot_rl_manager.model_registry import ModelRegistry
        from robot_rl_manager.policy.factory import create_policy_adapter, create_policy_backend
        from robot_rl_manager.policy.imu import PolicyImu
        from robot_rl_manager.policy.runtime import PolicyRuntime

        self.imu_type = PolicyImu
        self.joints = joints
        source = json.loads((models / "source.json").read_text())
        runtime_config = Path(source["runtime"]) / "config/humanoid"
        joint_configs = load_joint_configs(str(runtime_config / "robot_joints_sim.yaml"))
        self.joint_names = [joint.name for joint in joint_configs]
        registry = ModelRegistry(str(runtime_config / "rl_models.yaml"), "z01_pa_walk",
                                 str(runtime_config / "default_prepare.yaml"))
        self.policies = {}
        for name in ("z01_pa_walk", "t4_kicking", "z01_amp_recovery"):
            info = registry.get(name)
            backend = create_policy_backend(info.policy_backend)
            backend.configure_runtime_options({"intra_op_num_threads": 1})
            policy = PolicyRuntime(joint_configs, backend, create_policy_adapter(info.policy_adapter))
            policy.load(replace(info, file=str(models / Path(info.file).name)))
            self.policies[name] = policy
        self.reference = self.targets(self.policies["z01_pa_walk"].build_model_profile_commands("run"))
        predict, contract, metadata, normalized = load_velocity_predictor(models / "v27.onnx")
        self.odometry_joints = contract.joint_names
        self.odom = VelocityEstimator(contract, metadata["mean"], metadata["std"], predict,
                                      normalized_input=normalized)

    def targets(self, frame):
        commands = {command.joint_name: command for command in frame.commands}
        return [[commands[name].position, commands[name].kp, commands[name].kd] for name in self.joints]

    def dispatch(self, request):

        mode = request["mode"]
        policy_name = request["policy"]
        q = dict(zip(self.joints, request["q"], strict=True))
        dq = dict(zip(self.joints, request["dq"], strict=True))
        w, x, y, z = request["quat"]
        if mode == "odometry":
            output = self.odom.update(round(request["time"] * 1e9), {
                "joint_position": [q[name] for name in self.odometry_joints],
                "joint_velocity": [dq[name] for name in self.odometry_joints],
                "orientation_quat": (x, y, z, w),
                "gyro": request["gyro"],
            }, policy=policy_name, active=request["active"])
            return {"status": output.status, "position": output.position_xy.tolist(),
                    "orientation": output.orientation_xyzw.tolist()}

        policy = self.policies[policy_name]
        if request["reset"]:
            policy.reset()
        joints = Message(states=[
            Message(joint_name=name, position=q.get(name, 0.), velocity=dq.get(name, 0.))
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
        frame = policy.infer_commands(
            Message(linear=vector(vx, vy), angular=vector(z=wz)), joints, policy_imu=imu, ball=ball,
            target_destination=vector(*goal) if goal is not None else None,
            goal_normal=vector(*normal) if normal is not None else None, now_sec=request["time"],
        )
        return {"targets": self.targets(frame), "ended": policy.is_motion_end()}


def main():
    sys.dont_write_bytecode = True
    protocol = sys.stdout
    sys.stdout = sys.stderr
    models = Path(sys.argv[1])
    source = json.loads((models / "source.json").read_text())
    configure_imports(Path(source["runtime"]))
    joints = json.loads(sys.stdin.readline())
    motion = Motion(models, joints)

    def reply(data):
        print(json.dumps(data, allow_nan=False, separators=(",", ":")), file=protocol, flush=True)

    reply({"reference": motion.reference})
    for line in sys.stdin:
        reply(motion.dispatch(json.loads(line)))


if __name__ == "__main__":
    main()
