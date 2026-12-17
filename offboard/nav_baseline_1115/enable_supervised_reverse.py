"""Enable signed low-speed motion only for the user-requested supervised look-back."""
import json,sys
import baseline as b
meta=json.loads((b.session()/'manifest.json').read_text());rr=meta['robot_runtime'];enable='--disable' not in sys.argv
code='''import pathlib,json,signal,time,os,subprocess,py_compile
root=pathlib.Path('/home/ubuntu/ros2_ws/src/trace');r=pathlib.Path(__RUNTIME_PATH__)
health=json.loads((r/'robot_health.json').read_text())
if time.time()-health['stamp']>3 or health['last']['/trace/gate_state']['armed']:raise RuntimeError('must start freshly disarmed')
if any(abs(x[1])>1e-6 for x in health['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('motors nonzero')
source=root/'trace_autonomy/trace_autonomy/velocity_gate.py';text=source.read_text()
(r/'velocity_gate_before_reverse.py').write_text(text)
if "self.declare_parameter('allow_reverse'" not in text:
 text=text.replace("        self.enabled = False", "        self.declare_parameter('allow_reverse', False)\\n        self.enabled = False",1)
 old='v = min(0.06, max(0.0, self.command.linear.x))'
 if old not in text:raise RuntimeError('unexpected gate speed code')
 text=text.replace(old,"v = min(0.06, max(-0.03 if self.get_parameter('allow_reverse').value else 0.0, self.command.linear.x))")
 source.write_text(text);py_compile.compile(str(source),doraise=True)
owners=[]
for path in pathlib.Path('/proc').glob('[0-9]*/cmdline'):
 try:
  args=path.read_bytes().split(b'\\0')
  if len(args)>1 and args[1]==b'/home/ubuntu/ros2_ws/install/trace_autonomy/lib/trace_autonomy/velocity_gate':owners.append(int(path.parent.name))
 except (FileNotFoundError,PermissionError):pass
if len(owners)!=1:raise RuntimeError('expected one gate owner:'+str(owners))
os.kill(owners[0],signal.SIGINT)
end=time.monotonic()+4
while pathlib.Path('/proc/'+str(owners[0])).exists() and time.monotonic()<end:time.sleep(.05)
if pathlib.Path('/proc/'+str(owners[0])).exists():raise RuntimeError('previous gate did not exit')
env=os.environ.copy();env['TRACE_RUNTIME_DIR']=str(r)
p=subprocess.Popen(['ros2','run','trace_autonomy','velocity_gate','--ros-args','-p','allow_reverse:=__REVERSE_VALUE__'],stdin=subprocess.DEVNULL,stdout=open(r/'reverse_gate.log','a'),stderr=subprocess.STDOUT,start_new_session=True,env=env)
(r/'reverse_gate.process.json').write_text(json.dumps(dict(pid=p.pid,cmd=['ros2','run','trace_autonomy','velocity_gate'],scope='explicit user requested short supervised reverse',started=time.time())))
print('SUPERVISED_REVERSE_GATE_STARTED_DISARMED',p.pid)
'''.replace('__RUNTIME_PATH__',repr(rr)).replace('__REVERSE_VALUE__','true' if enable else 'false')
print(b.remote_python(code,timeout=20),flush=True)
