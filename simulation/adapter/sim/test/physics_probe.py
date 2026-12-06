#!/usr/bin/env python3
"""Isolated numerical diagnostic using the original vendor adapter and unchanged PD.

This does not change the server timestep or establish match-motion acceptance.
"""
import sys,types,importlib.util,math,argparse,json
from pathlib import Path
import mujoco as mj,numpy as np,yaml,onnxruntime as ort
NS=types.SimpleNamespace
for name,attrs in {'cv2':{},'robot_interfaces.msg':{'JointStates':object},'robot_rl_manager.policy.adapter':{'BasePolicyAdapter':object},'robot_rl_manager.policy.backend':{'ModelInput':dict},'robot_rl_manager.policy.context':{'PolicyContext':object}}.items():
 m=types.ModuleType(name);m.__dict__.update(attrs);sys.modules[name]=m
root=Path(__file__).resolve().parents[4]
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--runtime',type=Path,required=True)
p.add_argument('--server',type=Path,default=root.parent/'rcssservermj')
p.add_argument('--timestep',type=float,default=.005)
p.add_argument('--seconds',type=float,default=5.)
a=p.parse_args();rt=a.runtime.resolve()
if a.timestep<=0 or abs(round(.02/a.timestep)*a.timestep-.02)>1e-10:raise ValueError('timestep must divide the 20 ms control interval')
spec=importlib.util.spec_from_file_location('walk',rt/'install/robot_rl_manager/lib/python3.10/site-packages/robot_rl_manager/policy/adapters/z01_pa_walk.py');mod=importlib.util.module_from_spec(spec);sys.modules['walk']=mod;spec.loader.exec_module(mod);adapter=mod.Z01PaWalkPolicyAdapter()
cfg=yaml.safe_load((root/'simulation/.local/motion/z01_pa_walk.yaml').read_text());profiles={j['joint_name']:NS(**j) for j in cfg['joint_profiles']['run']['joints']};info=NS(**cfg['model'],joint_profiles={'run':NS(joints=profiles)})
sp=mj.MjSpec.from_file(str(a.server/'src/rcsssmj/resources/robots/Z01/robot.xml'));sp.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_PLANE,size=[30,30,.1]);sp.option.timestep=a.timestep
model=sp.compile();d=mj.MjData(model);mj.mj_forward(model,d)
opts=ort.SessionOptions();opts.intra_op_num_threads=1
net=ort.InferenceSession(str(root/'simulation/.local/motion/z01_pa_walk.onnx'),opts,providers=['CPUExecutionProvider'])
actual={n:n.replace('ankle_pitch','ankle_1').replace('ankle_roll','ankle_2') if 'ankle' in n else n for n in profiles if n not in ('waist_pitch','waist_roll')}
max_velocity=0.
for step in range(round(a.seconds/.02)):
 states={n:NS(joint_name=n,position=d.joint(actual[n]).qpos[0] if n in actual else 0.,velocity=d.joint(actual[n]).qvel[0] if n in actual else 0.) for n in profiles}
 q=d.qpos[3:7].copy();rot=np.empty(9);mj.mju_quat2Mat(rot,q);r=rot.reshape(3,3);e=[math.atan2(r[2,1],r[2,2]),math.asin(np.clip(-r[2,0],-1,1)),math.atan2(r[1,0],r[0,0])]
 imu=NS(angular_velocity=d.sensor('torso_gyro').data.copy(),euler_rad=e,orientation_quat=q)
 ctx=NS(model_info=info,dt_sec=.02,cmd_vel=NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)),require_model_info=lambda:info,require_joint_configs=lambda:[NS(name=n) for n in profiles],require_joint_states=lambda:NS(states=list(states.values())),require_policy_imu=lambda:imu)
 if step<6:targets=[j.position for j in profiles.values()]
 else:
  inputs=adapter.build_model_input(ctx);raw=net.run(None,{k:np.array([v],np.float32) for k,v in inputs.items()})[0].reshape(-1);targets=adapter.decode_action(raw,ctx)
 for (n,j),target in zip(profiles.items(),targets):
  if n not in actual:continue
  d.actuator(n+'_pos').ctrl=target;model.actuator(n+'_pos').gainprm[0]=j.kp;model.actuator(n+'_pos').biasprm[1]=-j.kp
  model.actuator(n+'_vel').gainprm[0]=j.kd;model.actuator(n+'_vel').biasprm[2]=-j.kd
 for _ in range(round(.02/sp.option.timestep)):mj.mj_step(model,d)
 if step>=50:max_velocity=max(max_velocity,max(abs(d.joint(n).qvel[0]) for n in actual.values()))
 if step%50==0:print(round(d.time,2),d.qpos[:3].round(3),np.round(e,3), round(max(abs(d.joint(n).qvel[0]) for n in actual.values()),3),flush=True)

print(json.dumps({"timestep":a.timestep,"duration":a.seconds,"max_joint_velocity_after_1s_rad_s":max_velocity,"final_torso_xyz":d.qpos[:3].tolist(),"policy":"official z01_pa_walk adapter; unmodified profile gains"}))
