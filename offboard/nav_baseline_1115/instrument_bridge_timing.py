"""Add bounded latency evidence without changing message or watchdog behavior."""
import pathlib,json,time,base64
import baseline
def patch(s):
 s=s.replace("b=packet(h,p);self.sock.sendall(b)","h=dict(h,wire_wall=time.time());b=packet(h,p);self.sock.sendall(b)")
 s=s.replace("self.callback(h,p)","h['_received_mono']=time.monotonic();h['_received_wall']=time.time();self.callback(h,p)")
 s=s.replace("self.clock_samples=deque();","self.timing={};self.clock_samples=deque();")
 needle="    self.pubs[key].publish(p)"
 extra="""    if key in ('scan','odom','depth'):
     now_mono=time.monotonic();receiver_now=self.robot_time();clock_wall=time.time()
     wire=h.get('wire_wall',h.get('sent',receiver_now));received=h.get('_received_wall',clock_wall);arrival=h.get('_received_mono',now_mono)
     adjustment=receiver_now-clock_wall if self.role=='computer' else 0.
     self.timing.setdefault(key,deque(maxlen=300)).append([received+adjustment-wire,now_mono-arrival,receiver_now-h.get('sent',receiver_now)])
"""
 assert needle in s;s=s.replace(needle,extra+needle)
 s=s.replace("root=pathlib.Path(os.environ.get('TRACE_RUNTIME_DIR','/tmp'));","d['transport_timing']={k:list(v) for k,v in self.timing.items()};root=pathlib.Path(os.environ.get('TRACE_RUNTIME_DIR','/tmp'));")
 compile(s,'offboard_bridge.py','exec');return s
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());state=json.loads(baseline.remote('cat '+meta['robot_runtime']+'/robot_health.json;'));assert not state['last']['/trace/gate_state']['armed']
p=baseline.ROOT/'trace_autonomy/trace_autonomy/offboard_bridge.py';(r/'computer_bridge_before_timing.py').write_bytes(p.read_bytes());p.write_text(patch(p.read_text()))
remote_source=baseline.remote_python("import pathlib;print((pathlib.Path('/home/ubuntu/ros2_ws/src/trace/trace_autonomy/trace_autonomy/offboard_bridge.py')).read_text())")
payload=base64.b64encode(patch(remote_source).encode()).decode()
code="""import pathlib,base64,subprocess,os,signal,time,json
p=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/trace_autonomy/trace_autonomy/offboard_bridge.py');p.with_name('offboard_bridge.before_timing_20261116.py').write_bytes(p.read_bytes());p.write_bytes(base64.b64decode(__PAYLOAD__))
r=pathlib.Path(__RUNTIME__);state=json.loads((r/'robot_health.json').read_text());assert not state['last']['/trace/gate_state']['armed'];old=json.loads((r/'robot_bridge.process.json').read_text())['pid'];os.killpg(old,signal.SIGINT);time.sleep(1);env=os.environ.copy();env['TRACE_RUNTIME_DIR']=str(r);cmd=['ros2','run','trace_autonomy','offboard_bridge','--role','robot'];proc=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=open(r/'robot_bridge_timing.log','a'),stderr=subprocess.STDOUT,start_new_session=True,env=env);(r/'robot_bridge.process.json').write_text(json.dumps({'pid':proc.pid,'cmd':cmd}));print('ROBOT_TIMING_STARTED_DISARMED')
""".replace('__PAYLOAD__',repr(payload)).replace('__RUNTIME__',repr(meta['robot_runtime']))
baseline.end_group('computer_bridge');print(baseline.remote_python(code));baseline.spawn('computer_bridge',['ros2','run','trace_autonomy','offboard_bridge','--role','computer','--port','18765']);print('BRIDGE_TIMING_ENABLED')
