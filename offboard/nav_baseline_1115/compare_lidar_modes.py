"""Stationary native driver comparison; ends this localization session, no chassis arm."""
import json,time
import baseline
s=baseline.service_stop()
if not s.get('success'):raise RuntimeError('disarm acknowledgement required')
for name in ['navigation','localization','mapping','scan_sync','odom_guard','line_odometry']:
 baseline.end_group(name)
meta=json.loads((baseline.session()/'manifest.json').read_text());rr=meta['robot_runtime']
code=f'''import os,json,pathlib,time,signal,subprocess,numpy as np,rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
root=pathlib.Path({rr!r});out={{'disarmed_static_only':True,'source_launch_unchanged':True,'modes':{{}}}}
def capture(topic,seconds):
 n=rclpy.create_node('baseline_scan_mode_capture');rows=[]
 n.create_subscription(LaserScan,topic,lambda m:rows.append(m),qos_profile_sensor_data)
 end=time.monotonic()+seconds
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
 n.destroy_node()
 if not rows:raise RuntimeError('no scans for '+topic)
 m=rows[-1];same=[x for x in rows if len(x.ranges)==len(m.ranges)];a=np.array([x.ranges for x in same]);valid=np.isfinite(a)&(a>.3)&(a<8)
 med=np.nanmedian(np.where(valid,a,np.nan),axis=0)
 return {{'count':len(rows),'rays':len(m.ranges),'angle_min':m.angle_min,'angle_increment':m.angle_increment,'scan_time':m.scan_time,
  'median_ranges':[float(x) if np.isfinite(x) else None for x in med],'valid_fraction':valid.mean(axis=0).tolist()}}
os.environ['ROS_DOMAIN_ID']='49';rclpy.init()
out['modes']['Sensitivity_current']=capture('/scan_raw',5);rclpy.try_shutdown()
found=[]
for p in pathlib.Path('/proc').iterdir():
 if not p.name.isdigit():continue
 try:cmd=(p/'cmdline').read_bytes()
 except (FileNotFoundError,PermissionError):continue
 if b'/lib/sllidar_ros2/sllidar_node' in cmd:found.append((int(p.name),cmd.decode(errors='replace')))
if len(found)!=1:raise RuntimeError('unexpected native lidar process count '+str(len(found)))
out['original_driver']=found;os.kill(found[0][0],signal.SIGINT)
time.sleep(1.)
os.environ['ROS_DOMAIN_ID']='46';rclpy.init()
for mode in ['Standard','Boost']:
 env=os.environ.copy();log=open(root/('lidar_mode_'+mode+'.log'),'w')
 cmd=['ros2','run','sllidar_ros2','sllidar_node','--ros-args','-r','__node:=baseline_scan_mode','-r','scan:=/diagnostic/scan',
  '-p','serial_port:=/dev/lidar','-p','serial_baudrate:=115200','-p','frame_id:=lidar_frame','-p','inverted:=false','-p','angle_compensate:=true','-p','scan_mode:='+mode]
 proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
 (root/('lidar_mode_'+mode+'.process.json')).write_text(json.dumps({{'pid':proc.pid,'cmd':cmd}}))
 try:out['modes'][mode]=capture('/diagnostic/scan',8)
 except Exception as e:out['modes'][mode]={{'error':str(e)}}
 finally:
  try:os.killpg(proc.pid,signal.SIGINT)
  except ProcessLookupError:pass
  try:proc.wait(timeout=3)
  except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=3)
  log.close()
rclpy.try_shutdown();(root/'lidar_mode_comparison.json').write_text(json.dumps(out));print(json.dumps(out),flush=True)
'''
x=json.loads(baseline.remote_python(code,timeout=55));baseline.save(baseline.session()/'lidar_mode_comparison.json',x)
print(json.dumps({k:{i:v for i,v in d.items() if i not in ['median_ranges','valid_fraction']} for k,d in x['modes'].items()}),flush=True)
