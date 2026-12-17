import json, math, pathlib, time
import baseline as b
session=b.session();meta=json.loads((session/'manifest.json').read_text())
anchor=json.loads((session/'site_anchor_current.json').read_text())
if anchor.get('session_id')!=meta.get('session_id') or not anchor.get('site_frame'):
    raise RuntimeError('site anchor/session mismatch')
site=[0.,0.,anchor['site_from_odom'][2]]
x0,y0,theta=anchor['site_from_odom']
def site_to_odom(x,y):
    c,s=math.cos(theta),math.sin(theta)
    return [c*(x-x0)+s*(y-y0),-s*(x-x0)+c*(y-y0)]
corners=[site_to_odom(x,y) for x,y in ((0,0),(3,0),(3,4),(0,4))]
xs=[p[0] for p in corners];ys=[p[1] for p in corners]
region={
 'confirmed':True,'frame':'odom',
 'xmin':min(xs),'xmax':max(xs),'ymin':min(ys),'ymax':max(ys),
 'robot_radius':0.32,'session_id':meta['session_id'],
 'region_version':'P1_upright_3x4_user_confirmed_20261120',
 'source':'User confirmed full 3m x 4m upright activity area, lower-left origin, x right and y up. Converted through the current-epoch user-measured site anchor.',
 'site_frame':anchor['site_frame'],'site_from_odom':anchor['site_from_odom'],
 'site_polygon_odom':corners,'motion_permitted':True
}
if not(region['xmin']<region['xmax'] and region['ymin']<region['ymax']):
    raise RuntimeError('invalid transformed user boundary')
health=json.loads(b.remote("cat "+meta['robot_runtime']+"/robot_health.json;"))
now=time.time();last=health['last'];gate=last['/trace/gate_state'];motors=last['/ros_robot_controller/set_motor'];cmd=last['/trace/driver_cmd']
if now-health['stamp']>3 or gate['armed'] or any(abs(speed)>1e-9 for _,speed in motors['motor_rps']) or any(abs(cmd[k])>1e-9 for k in ('linear_x','linear_y','angular_z')):
    raise RuntimeError('robot must be freshly verified disarmed with zero motor commands')
region['written_at']=now
code='''import json,pathlib,os,time,hashlib
p=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/autonomy_region.json')
raw=json.dumps(REGION,ensure_ascii=False,indent=2)+'\\n'
tmp=p.with_suffix('.json.tmp')
tmp.write_text(raw,encoding='utf-8');os.replace(tmp,p)
print(json.dumps(dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),region=json.loads(p.read_text()))))
'''.replace('REGION',repr(region))
remote=json.loads(b.remote_python(code))
b.save(session/'p1_upright_activity_region.json',region)
# The computer-side bounded-map node reads this copy directly in WSL.
b.save(b.ROOT/'autonomy_region.json',region)
meta.update(user_site_region=region,boundary_binding_verified=False,motion_permitted=False)
b.save(session/'manifest.json',meta)
print(json.dumps(dict(remote=remote,session=str(session),target_site=[.5,3.,0.],motion_gate_armed=False),ensure_ascii=False))
