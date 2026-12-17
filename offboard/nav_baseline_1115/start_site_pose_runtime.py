"""Start only the site-pose display if a current anchor exists."""
import pathlib
import json
import baseline as b
r=b.session();record=r/'site_pose.process.json'
if record.exists():
    previous=json.loads(record.read_text());cmd=pathlib.Path('/proc/'+str(previous['pid'])+'/cmdline')
    if cmd.exists() and 'site_pose_runtime' in cmd.read_bytes().decode(errors='replace'):
        raise RuntimeError('site pose runtime already active')
if not (r/'site_anchor_current.json').exists():
    raise RuntimeError('user-measured site anchor is missing')
p=b.spawn('site_pose',['python3','-u',str(b.TOOLS/'site_pose_runtime.py')])
print(json.dumps(dict(pid=p.pid,output='/trace/site_pose',health=str(r/'site_pose_health.json'),motion_permitted=False)))
