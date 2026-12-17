"""Bound image bandwidth before qualifying current load; no motion."""
import json,pathlib,time
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text());rr=meta['robot_runtime']
code='''import pathlib,signal,os,json,time,subprocess
p=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/trace_autonomy/trace_autonomy/offboard_bridge.py');s=p.read_text()
backup=pathlib.Path(__RUNTIME_PATH__)/'offboard_bridge_before_classroom_bandwidth.py';backup.write_text(s)
lines=s.splitlines();matches=[i for i,line in enumerate(lines) if 'last_capture.get(key,0)' in line]
if len(matches)!=1:raise RuntimeError('bandwidth patch mismatch: '+repr(matches))
i=matches[0]
intervals=[j for j,line in enumerate(lines) if line.strip().startswith('interval={')]
if intervals:
 lines[intervals[0]]="   interval={'rgb':.75,'info':.5,'depth':.10}[key]"
 for j in reversed(intervals[1:]):lines.pop(j)
else:
 lines[i:i+1]=["   interval={'rgb':.75,'info':.5,'depth':.10}[key]",
               '   if time.monotonic()-self.last_capture.get(key,0)<interval:return']
for i,line in enumerate(lines):
 if line=="  if self.role=='robot' and key=='depth':" and i+3<len(lines) and 'deserialize_message(raw,Image)' in lines[i+1]:
  del lines[i:i+4];break
seen_numpy=False;clean=[]
for line in lines:
 if line=='import numpy as np':
  if seen_numpy:continue
  seen_numpy=True
 clean.append(line)
s=chr(10).join(clean)+chr(10)
compile(s,str(p),'exec');p.write_text(s)
processes=[]
for q in pathlib.Path('/proc').iterdir():
 if q.name.isdigit():
  try:cmd=(q/'cmdline').read_bytes().replace(bytes([0]),b' ').decode()
  except OSError:continue
  if '/lib/trace_autonomy/offboard_bridge --role robot' in cmd:processes.append(int(q.name))
if len(processes)>1:raise RuntimeError('robot bridge ownership unclear: '+str(processes))
if processes:
 os.kill(processes[0],signal.SIGINT);time.sleep(1)
runtime=pathlib.Path(__RUNTIME_PATH__);env=os.environ.copy();env['TRACE_RUNTIME_DIR']=str(runtime)
cmd=['ros2','run','trace_autonomy','offboard_bridge','--role','robot']
log=open(runtime/'robot_bridge_classroom.log','a')
proc=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,env=env)
(runtime/'robot_bridge.process.json').write_text(json.dumps(dict(pid=proc.pid,cmd=cmd)))
print(json.dumps(dict(stopped_bridge=processes,restarted_pid=proc.pid,source=str(p),patched=True)))
'''.replace('__RUNTIME_PATH__',repr(rr))
print(b.remote_python(code,timeout=20))
b.end_group('image_processing')
b.spawn('image_processing',['ros2','run','trace_autonomy','image_processing','--ros-args','-p','use_sim_time:=true'])
b.save(r/'classroom_transport_change.json',dict(at=time.time(),rgb_interval_s=.75,info_interval_s=.5,depth_interval_s=.10,timestamps_unchanged=True,safety_thresholds_unchanged=True))
