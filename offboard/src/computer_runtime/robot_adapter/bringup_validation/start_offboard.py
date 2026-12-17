#!/usr/bin/env python3
"""Start sensor transport, checked localization and SLAM; never arm motors."""
import pathlib,subprocess,os,json,time
root=pathlib.Path('/home/ubuntu/ros2_ws/src/trace');r=root/'data/offboard_runtime';r.mkdir(parents=True,exist_ok=True)
if (root/'data/localization_fault.json').exists():raise RuntimeError('Localization fault remains latched; confirm physical origin recovery before restart')
for name in ('computer_bridge','processing','mapping'):
 pidfile=r/(name+'.pid')
 if pidfile.exists():
  old=pathlib.Path('/proc')/pidfile.read_text().strip()/'cmdline'
  if old.exists() and b'trace_autonomy' in old.read_bytes():raise RuntimeError('Already running: '+name)
env=os.environ.copy();env.update(ROS_DOMAIN_ID='48',TRACE_RUNTIME_DIR=str(r),TRACE_DATA_DIR='/mnt/e/robot engineer/TRACE/offboard/data',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
def start(name,cmd):
 p=subprocess.Popen(cmd,stdout=open(r/(name+'.log'),'w'),stderr=subprocess.STDOUT,start_new_session=True,env=env);(r/(name+'.pid')).write_text(str(p.pid));return p
start('computer_bridge',['ros2','run','trace_autonomy','offboard_bridge','--role','computer','--port','18765'])
end=time.monotonic()+30
while time.monotonic()<end:
 try:
  state=json.loads((r/'computer_bridge_health.json').read_text())
  if state['connected'] and state.get('clock_offset') is not None and state.get('clock_rtt',9)<.1:break
 except (FileNotFoundError,json.JSONDecodeError):pass
 time.sleep(.2)
else:raise RuntimeError('sensor link or clock not ready; motors remain disarmed')
a=json.loads((r/'handoff_anchor.json').read_text())['anchor']
start('processing',['ros2','launch','trace_autonomy','offboard_processing.launch.py']+[k+':='+str(v) for k,v in zip(('origin_x','origin_y','origin_yaw'),a)])
time.sleep(5)
start('mapping',['ros2','launch','trace_autonomy','mapping.launch.py'])
print('OFFBOARD_SENSOR_MAPPING_STARTED_NO_ARM',flush=True)
