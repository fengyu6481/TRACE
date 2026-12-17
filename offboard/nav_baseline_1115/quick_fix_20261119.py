"""Repair inspected sources only; never start nodes, sensors or motion."""
import base64
import hashlib
import json
import pathlib
import subprocess
import time

TOOLS = pathlib.Path(__file__).resolve().parent
OUT = TOOLS.parent / 'data' / ('repair_20261119_' + time.strftime('%H%M%S'))
OUT.mkdir()
ROOT = '/home/ubuntu/ros2_ws/src/trace'
REMOTE = "source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; python3 -"

def execute(host, source):
    if host == 'computer':
        command = ['wsl', '-d', 'TRACE-Humble', '--exec', 'bash', '--noprofile', '--norc', '-c', REMOTE]
    else:
        command = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', 'jetauto',
                   'docker exec -i -u ubuntu -w /home/ubuntu/ros2_ws jetauto /bin/bash --noprofile --norc -c ' + __import__('shlex').quote(REMOTE)]
    result = subprocess.run(command, input=source, text=True, capture_output=True, timeout=45, encoding='utf-8', errors='replace')
    if result.returncode:
        raise RuntimeError(host + ': ' + result.stdout + result.stderr)
    return result.stdout

def change_once(text, old, new):
    if text.count(old) != 1:
        raise RuntimeError('source mismatch: ' + repr(old[:100]))
    return text.replace(old, new, 1)

report = {'at': time.time(), 'motion_started': False, 'sensors_started': False, 'files': []}
for host in ('computer', 'robot'):
    source = execute(host, "import pathlib,json; p=pathlib.Path(" + repr(ROOT) + "); print(json.dumps({k:(p/k).read_text() for k in ['trace_autonomy/trace_autonomy/offboard_bridge.py']" + ("+['trace_autonomy/trace_autonomy/image_processing.py']" if host == 'computer' else '') + "}))")
    files = json.loads(source)
    for rel, original in files.items():
        backup = OUT / host / rel
        backup.parent.mkdir(parents=True, exist_ok=True)
        backup.write_text(original, encoding='utf-8')
        text = original
        if rel.endswith('offboard_bridge.py'):
            # ROS sensor samples are replaceable; service traffic must retain FIFO order.
            text = change_once(text, 'self.inbox=queue.SimpleQueue();', 'self.inbox=queue.SimpleQueue();self.latest_ros={};self.inbox_lock=threading.Lock();self.replaced_ros=0;')
            text = change_once(text, '  else:self.inbox.put((h,p))', "  elif h.get('kind')=='ros':\n   with self.inbox_lock:\n    key=h['key'];self.replaced_ros+=int(key in self.latest_ros);self.latest_ros[key]=(h,p)\n  else:self.inbox.put((h,p))")
            text = change_once(text, '  for _ in range(100):\n   try:h,p=self.inbox.get_nowait()', "  with self.inbox_lock:\n   pending=list(self.latest_ros.values());self.latest_ros.clear()\n  for item in pending:self.inbox.put(item)\n  for _ in range(100):\n   try:h,p=self.inbox.get_nowait()")
            old = "print('BRIDGE_HEALTH',json.dumps(d,allow_nan=False),flush=True)"
            new = "print('BRIDGE_HEALTH',json.dumps({k:v for k,v in d.items() if k!='transport_timing'},allow_nan=False),flush=True)"
            text = change_once(text, old, new)
            text = change_once(text, "d['transport_timing']={k:list(v) for k,v in list(self.timing.items())};", "d['replaced_ros_samples']=self.replaced_ros;d['transport_timing']={k:list(v) for k,v in list(self.timing.items())};")
        else:
            # Repeated string patching had expanded this same conditional four times.
            lines = text.splitlines()
            for i, line in enumerate(lines):
                if 'h,w=color.shape[:2];color=cv2.resize' in line:
                    lines[i] = "  h,w=color.shape[:2];color=cv2.resize(color,(w//2,h//2),interpolation=cv2.INTER_AREA);depth=depth[::2,::2].copy() if depth.shape[:2]==(h,w) else depth"
            text = '\n'.join(lines) + '\n'
            text = change_once(text, '  self.create_timer(.04,self.tick)', '  self.create_timer(.04,self.tick)\n  self.create_timer(1.,self.health)')
            start = text.index("  r=pathlib.Path(os.environ.get('TRACE_RUNTIME_DIR'")
            end = text.index('\ndef main():', start)
            text = text[:start] + '''
 def health(self):
  now=self.get_clock().now().nanoseconds*1e-9
  age=lambda stamp: now-stamp if stamp else None
  r=pathlib.Path(os.environ.get('TRACE_RUNTIME_DIR','/tmp'));r.mkdir(parents=True,exist_ok=True)
  d=dict(host='computer',pairs=self.count,depth_diagnostics=dict(self.depth_stats),stamp=now,
         rgb_age=age(self.stamp(self.rgb[-1])) if self.rgb else None,
         depth_age=age(self.stamp(self.depth[-1])) if self.depth else None,
         seconds_since_depth_input=time.monotonic()-self.depth_last_input if self.depth_last_input else None,
         seconds_since_depth_publish=time.monotonic()-self.depth_last_publish if self.depth_last_publish else None)
  p=r/'image_processing_health.tmp';p.write_text(json.dumps(d));p.replace(r/'image_processing_health.json')
''' + text[end:]
        compile(text, rel, 'exec')
        before = hashlib.sha256(original.encode()).hexdigest()
        after = hashlib.sha256(text.encode()).hexdigest()
        staged = OUT / ('staged_' + host) / rel
        staged.parent.mkdir(parents=True, exist_ok=True)
        staged.write_text(text, encoding='utf-8')
        payload = base64.b64encode(text.encode()).decode()
        deploy = "import pathlib,hashlib,base64,time; p=pathlib.Path(" + repr(ROOT+'/'+rel) + "); old=p.read_bytes(); assert hashlib.sha256(old).hexdigest()==" + repr(before) + "; backup=p.with_name(p.name+'.before_20261119_'+str(time.time_ns())); backup.write_bytes(old); data=base64.b64decode("+repr(payload)+"); compile(data,str(p),'exec'); p.write_bytes(data); print(hashlib.sha256(p.read_bytes()).hexdigest())"
        observed = execute(host, deploy).strip()
        assert observed == after, observed
        report['files'].append(dict(host=host,path=ROOT+'/'+rel,before=before,after=after))
        print('PATCHED', host, rel, flush=True)
(OUT/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
(TOOLS/'last_repair_dir.txt').write_text(str(OUT),encoding='utf-8')
print('REPAIR_DIR', OUT, flush=True)
