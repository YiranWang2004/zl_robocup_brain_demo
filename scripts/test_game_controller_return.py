#!/usr/bin/env python3
"""仅回环运行Brain INITIAL状态，验证真实v4/v2回传；需先加载编译环境。"""
import os,subprocess,socket,time,signal,struct,argparse,tempfile
from pathlib import Path
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--brain',type=Path,required=True)
args=parser.parse_args()
root=str(Path(__file__).resolve().parents[1])
work=tempfile.TemporaryDirectory(prefix='z01_gc_return_')
log_path=str(Path(work.name)/'brain_return.log')
os.environ.update(ROS_DOMAIN_ID='188',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
os.environ.pop('CYCLONEDDS_URI',None)
import rclpy
from game_controller_interface.msg import GameControlData, RobotInfo
cmd=[str(args.brain.resolve()),'--ros-args','--params-file',root+'/src/brain/config/config.yaml']
for arg in ['tree_file_path:='+root+'/src/brain/behavior_trees/game.xml','game.team_id:=29','game.player_id:=2','enable_com:=false','comm.multi_instance:=true','comm.mujoco_local_only:=true','game.agent_mode:=false']:
 cmd+=['-p',arg]
f=open(log_path,'w')
sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.bind(('127.0.0.1',3939));sock.settimeout(.1)
rclpy.init();node=rclpy.create_node('gc_return_test');pub=node.create_publisher(GameControlData,'/soccer/game_controller',10)
p=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT)
try:
 for version in [20,12]:
  msg=GameControlData();msg.version=version;msg.players_per_team=3;msg.state=0;msg.source_ip='127.0.0.1';msg.kick_off_team=29
  for i,t in enumerate(msg.teams):
   t.team_number=29+i;t.players=[RobotInfo() for _ in range(11)]
  deadline=time.monotonic()+15;got=False
  while time.monotonic()<deadline:
   assert p.poll() is None,open(log_path).read()[-3000:]
   pub.publish(msg);rclpy.spin_once(node,timeout_sec=.05)
   try:data,_=sock.recvfrom(1024)
   except socket.timeout:continue
   if version==20 and len(data)==32 and data[4]==4:
    values=struct.unpack('<4sBBBB6f',data);assert values[:5]==(b'RGrt',4,2,29,0);assert values[8]==-1.;got=True;print('Brain实际v4回传通过',values);break
   if version==12 and data==b'RGrt'+bytes([2,29,2,2]):got=True;print('Brain实际v2回传通过');break
  assert got,'未收到期望状态回传'
finally:
 p.send_signal(signal.SIGINT)
 try:p.wait(timeout=4)
 except subprocess.TimeoutExpired:p.kill();p.wait()
 f.close();sock.close();node.destroy_node();rclpy.shutdown();work.cleanup()
