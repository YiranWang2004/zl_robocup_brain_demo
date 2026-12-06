#!/usr/bin/env python3
"""Audit Z01 model attachment, sensor ordering and camera FK against MuJoCo."""
import argparse
import os
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
import mujoco
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--server',type=Path,default=Path(__file__).resolve().parents[5]/'dancer-rcssservermj')
a=p.parse_args()
a.server=a.server.resolve()
working_dir=TemporaryDirectory(prefix="z01-model-contract-")
os.chdir(working_dir.name)
spec=mujoco.MjSpec.from_file(str(a.server/'src/rcsssmj/resources/robots/Z01/robot.xml'))
standalone=spec.compile()
world=mujoco.MjSpec();world.worldbody.add_frame().attach_body(spec.body('torso'),'test-','')
model=world.compile();data=mujoco.MjData(model)
assert (model.nq,model.nv,model.nu,model.ntendon,model.neq)==(40,39,87,4,4)
assert model.nsensor==62
positions=[];velocities=[]
for i in range(model.nsensor):
 sensor=model.sensor(i)
 if sensor.type[0]==mujoco.mjtSensor.mjSENS_JOINTPOS:positions.append(sensor.objid[0])
 if sensor.type[0]==mujoco.mjtSensor.mjSENS_JOINTVEL:velocities.append(sensor.objid[0])
assert positions==velocities and len(positions)==29
for side in ('left','right'):
 for semantic,motor in [('pitch','1'),('roll','2')]:
  name=f'{side}_ankle_{semantic}'
  jid=model.joint(f'test-{side}_ankle_{motor}').id
  assert model.sensor('test-q_'+name).objid[0]==jid
  for suffix in ('tau','pos','vel'):assert model.actuator(f'test-{name}_{suffix}').trnid[0]==jid

def ry(a):
 c,s=np.cos(a),np.sin(a);return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def rz(a):
 c,s=np.cos(a),np.sin(a);return np.array([[c,-s,0],[s,c,0],[0,0,1]])
rng=np.random.default_rng(1204)
for _ in range(50):
 q=rng.normal(size=4);q/=np.linalg.norm(q);data.qpos[3:7]=q
 hy,hp=rng.uniform(-1,1),rng.uniform(-.4,.4)
 data.joint('test-head_yaw').qpos[0]=hy;data.joint('test-head_pitch').qpos[0]=hp
 mujoco.mj_forward(model,data)
 torso=data.body('test-torso');rot=torso.xmat.reshape(3,3);yaw=np.arctan2(rot[1,0],rot[0,0]);tilt=rz(-yaw)@rot
 expected=tilt@(np.array([.0005,0,.325])+rz(hy)@(np.array([0,0,.054])+ry(hp)@np.array([.065162,0,.0934945])))
 observed=rz(-yaw)@(data.site('test-camera').xpos-torso.xpos)
 np.testing.assert_allclose(observed,expected,atol=1e-10)
 np.testing.assert_allclose(rz(-yaw)@data.site('test-camera').xmat.reshape(3,3),tilt@rz(hy)@ry(hp+.628319),atol=1e-10)
print('PASS: model attachment, parallel ankle mapping, 29 ordered feedback pairs, 50 camera FK poses')

# Compare the client's map against the server's real field construction.
sys.path.insert(0,str(a.server/'src'))
from rcsssmj.games.soccer.soccer_fields import create_soccer_field
from rcsssmj.games.soccer.sim.soccer_sim import SoccerSimulation
probe=Path(__file__).resolve().parents[4]/'simulation/build/field_test'
rows=subprocess.check_output([str(probe)],text=True).splitlines()
for name,version in [('middle','hsl_m_26'),('large','hsl_l_26')]:
 scene=SoccerSimulation(create_soccer_field(version))._create_world()
 actual=sorted((site.name[0].upper(),round(site.pos[0],6),round(site.pos[1],6)) for site in scene.sites if site.name.endswith('-vismarker') and site.name[0] in 'ltxp')
 expected=sorted((parts[1],round(float(parts[2]),6),round(float(parts[3]),6)) for row in rows if (parts:=row.split())[0]==name)
 assert actual==expected,(name,actual,expected)
 print(f'PASS: {name} all {len(actual)} field markers match the existing server')
