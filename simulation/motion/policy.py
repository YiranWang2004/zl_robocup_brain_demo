"""In-process bindings for the external, unmodified Z01 Python runtime."""
import copy
import json
import sys
from types import ModuleType, SimpleNamespace as Message

import numpy as np
import yaml

WALK, KICK, RISE = "z01_pa_walk", "t4_kicking", "z01_amp_recovery"
LOCKED = {"waist_pitch", "waist_roll"}


def module(name, **members):
    mod = ModuleType(name)
    vars(mod).update(members)
    sys.modules[name] = mod
    return mod


def bind_runtime(root):
    """Expose only message containers and the two package-directory lookups."""
    manifest = json.loads((root / "manifest.json").read_text())
    if (manifest["product"], manifest["version"], manifest["architecture"]) != ("zl_robot", "1.2.28.1", "amd64"):
        raise ValueError(f"expected signed zl_robot 1.2.28.1 amd64 at {root}")

    def prefix(name):
        path = root / "install" / name
        if not path.is_dir():
            raise FileNotFoundError(path)
        return path

    for pkg in ("robot_rl_manager", "robot_odometry"):
        sys.path.insert(0, str(prefix(pkg) / "lib/python3.10/site-packages"))
    lookup = module("ament_index_python.packages", PackageNotFoundError=FileNotFoundError,
                    get_package_prefix=lambda n: str(prefix(n)),
                    get_package_share_directory=lambda n: str(prefix(n) / "share" / n))
    module("ament_index_python", packages=lookup)
    module("geometry_msgs", msg=module("geometry_msgs.msg", Point=Message, Twist=Message, Vector3=Message))

    class Commands:
        TYPE_ZERO_MOMENT, TYPE_DAMPING, TYPE_PREPARE, TYPE_RUN = 1, 2, 3, 4

        def __init__(self):
            self.commands = []

    module("robot_interfaces", msg=module("robot_interfaces.msg", JointCommand=Message,
                                          JointCommands=Commands, JointStates=Message))


def vector(x, y, z):
    return Message(x=x, y=y, z=z)


def header(t):
    sec, ns = divmod(round(t * 1e9), 10**9)
    return Message(stamp=Message(sec=sec, nanosec=ns))


class Policies:
    def __init__(self, root, names):
        bind_runtime(root)
        from robot_rl_manager.model_registry import ModelRegistry
        from robot_rl_manager.joint_command_builder import load_joint_configs
        from robot_rl_manager.policy.runtime import PolicyRuntime
        from robot_rl_manager.policy.onnx import OnnxPolicyBackend
        from robot_rl_manager.policy.adapters import z01_pa_walk, z01_amp_recovery, t4_kicking
        from robot_rl_manager.policy.imu import PolicyImu
        from robot_rl_manager.ankle_space_converter import convert_joint_commands
        from robot_rl_manager.recovery.recovery_detector import RecoveryDetector
        from fullbody_odometry.predictor import load_velocity_predictor
        from fullbody_odometry.runtime import VelocityEstimator

        self.names = tuple(names)
        self.convert = convert_joint_commands
        self.make_imu = PolicyImu
        cfg = root / "config/humanoid"
        self.registry = ModelRegistry(str(cfg / "rl_models.yaml"), WALK, str(cfg / "default_prepare.yaml"))
        joints = load_joint_configs(str(cfg / "robot_joints_sim.yaml"))
        self.joints = [j.name for j in joints]
        if len(self.names) != 29 or len(set(names)) != 29 or set(self.joints) != set(names) | LOCKED:
            raise ValueError("Z01 requires all 29 server joint names")
        # Check the active indices, not the size of the deployment profiles.
        for adapter in (z01_pa_walk, z01_amp_recovery):
            observed = [adapter.AMP_REAL_JOINT_NAMES[i] for i in adapter.AMP_POLICY_IDX]
            if len(observed) != 27 or set(observed) != set(names)-{"head_yaw","head_pitch"}:
                raise ValueError("unexpected body policy joint contract")
        if len(t4_kicking.OBS_JOINT_NAMES) != 29 or set(t4_kicking.OBS_JOINT_NAMES) != set(names):
            raise ValueError("unexpected kick policy joint contract")
        self.policies = {}
        for key, adapter in ((WALK, z01_pa_walk.Z01PaWalkPolicyAdapter),
                             (KICK, t4_kicking.T4KickingPolicyAdapter),
                             (RISE, z01_amp_recovery.Z01AmpRecoveryPolicyAdapter)):
            info = self.registry.get(key)
            self.registry.validate_model(key, len(joints), self.joints)
            if info.ankle_in_series != (key == RISE) or info.control_frequency_hz != 50:
                raise ValueError(f"incompatible runtime profile {key}")
            policy = PolicyRuntime(joints, OnnxPolicyBackend(), adapter())
            policy.load(info)
            self.policies[key] = policy
        detector_file = root / "install/robot_bringup/share/robot_bringup/config/recovery_params.yaml"
        config = yaml.safe_load(detector_file.read_text())["/**"]["ros__parameters"]
        self.detector = RecoveryDetector(**{k: v for k,v in config.items()
                                            if k.startswith(("fall_", "recovered_"))})
        predictor, self.contract, meta, normalized = load_velocity_predictor(
            root / "install/robot_odometry/share/robot_odometry/model/fullbody.onnx")
        if set(self.contract.joint_names) != set(names):
            raise ValueError("incompatible fullbody joint order")
        self.new_estimator = lambda: VelocityEstimator(self.contract, meta["mean"], meta["std"],
                                                        predictor, normalized_input=normalized)
        self.reset()

    def reset(self):
        self.registry.switch(WALK)
        self.active = WALK
        self.previous = None
        self.transition = None
        self.damped = False
        self.detector.reset()
        self.detector.handle_model_change(0, False)
        self.estimator = self.new_estimator()
        for policy in self.policies.values():
            policy.reset()

    def feedback(self, t, sensor, series):
        if set(sensor) != set(self.names):
            raise ValueError("incomplete or unexpected joint feedback")
        # The recovery adapter validates its full intermediate table before
        # selecting the 27 policy joints. No locked joints on the server wire.
        states = [Message(joint_name=n, position=q, velocity=v, effort=0., kp=0., kd=0.)
                  for n, (q,v) in sensor.items()]
        if series:
            states.extend(Message(joint_name=n, position=0., velocity=0., effort=0., kp=0., kd=0.)
                          for n in sorted(LOCKED))
            self.convert(states, from_series=False, to_series=True)
        return Message(header=header(t), states=states)

    def motors(self, commands):
        by_name = {c.joint_name: c for c in commands}
        if set(by_name) != set(self.joints) or len(commands) != len(by_name):
            raise ValueError("incomplete or duplicate actuator output")
        if any(by_name[n].position != 0 for n in LOCKED):
            raise ValueError("policy moved a locked waist axis")
        values = [(c.position,c.velocity,c.kp,c.kd,c.effort) for c in map(by_name.get,self.names)]
        if not np.isfinite(values).all():
            raise ValueError("non-finite actuator output")
        return values

    def odometry(self, tick, sensor, quat, gyro, accel):
        if self.previous is None or self.active == RISE or self.damped:
            self.estimator.invalidate("no active walking or kicking sample")
            return None
        joints = self.contract.joint_names
        sample = dict(joint_position=np.array([sensor[n][0] for n in joints]),
                      joint_velocity=np.array([sensor[n][1] for n in joints]),
                      joint_target=np.array([self.previous[n].position for n in joints]),
                      orientation_quat=np.array([*quat[1:],quat[0]]),
                      gyro=np.asarray(gyro), imu_acc=np.asarray(accel))
        result = self.estimator.update(tick*20_000_000, sample, policy=self.active)
        if result.status == "OK":
            return [*result.position_xy, *result.orientation_xyzw]
        return None

    def switch(self, key, t):
        if key == self.active:
            return
        self.policies[key].reset()
        self.registry.switch(key)
        self.active = key
        self.detector.handle_model_change(round(t*1e9), key == RISE)
        # The stored command is in motor space. The vendor's transition
        # filter blends position and gains in the *new* policy's space.
        old = copy.deepcopy(self.previous)
        if old and key == RISE:
            self.convert(list(old.values()), from_series=False, to_series=True)
        self.transition = (old, self.registry.get(key).transition_frames, 0)

    def step(self, tick, sensor, quat, gyro, accel, control):
        from scipy.spatial.transform import Rotation
        t = tick / 50.
        if control.reset:
            self.reset()
        rpy = Rotation.from_quat([*quat[1:],quat[0]]).as_euler("xyz").tolist()
        imu = self.make_imu(rpy, quat, gyro, [0.,0.,0.])
        feedback = self.feedback(t, sensor, self.active == RISE)
        self.detector.update_joint_states(feedback)
        obs = self.detector.observe(*np.rad2deg(rpy))
        if obs is None:
            raise ValueError("invalid recovery observation")
        fallen = self.detector.is_fallen(obs,t)
        want = self.active
        if control.action == "damp":
            self.damped = True
        elif control.action in ("reinit", "walk", "ready"):
            self.damped = False
        if control.prepare or self.damped:
            want = WALK
        elif self.active == RISE:
            if not control.recover or self.detector.is_recovered(obs,t):
                want = WALK
        elif fallen:
            want = RISE if control.recover else WALK
        elif not control.kick or control.action == WALK or self.policies[self.active].is_motion_end():
            want = WALK
        elif control.action == KICK:
            want = KICK
        if control.prepare or want == RISE:
            self.estimator.invalidate("placement or recovery")
            odom = None
        else:
            odom = self.odometry(tick, sensor, quat, gyro, accel)
        if want != self.active:
            self.switch(want, t)
            feedback = self.feedback(t, sensor, want == RISE)
        policy = self.policies[self.active]
        recovery = 3 if self.active == RISE else (2 if fallen else 0)
        if self.damped:
            commands = policy.build_damping_commands().commands
        elif control.prepare:
            commands = policy.build_prepare_commands("stand").commands
        else:
            x,y,w = control.velocity if control.move and not recovery else (0.,0.,0.)
            velocity = Message(linear=vector(x,y,0.),angular=vector(0.,0.,w))
            commands = policy.infer_commands(
                velocity, feedback, policy_imu=imu, now_sec=t, ball=control.ball,
                target_destination=control.destination, goal_normal=control.normal).commands
            if self.active == WALK and control.head is not None:
                for command in commands:
                    if command.joint_name == "head_yaw":
                        command.position = control.head[0]
                    elif command.joint_name == "head_pitch":
                        command.position = control.head[1]
            if self.transition:
                old, frames, i = self.transition
                if old and i < frames:
                    for c in commands:
                        for field in ("position","kp","kd"):
                            initial = getattr(old[c.joint_name],field)
                            setattr(c,field,initial+(getattr(c,field)-initial)*(i/frames))
                self.transition = (old,frames,i+1) if i+1 < frames else None
        if self.active == RISE:
            self.convert(commands, from_series=True, to_series=False)
        values = self.motors(commands)
        self.previous = {c.joint_name:c for c in commands}
        return values, self.active, recovery, odom, self.damped
