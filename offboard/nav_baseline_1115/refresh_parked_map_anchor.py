"""Apply a qualified fresh parked map pose while preserving the map/site frame."""
import argparse,json,math,pathlib,time,py_compile
import baseline as b
p = argparse.ArgumentParser()
p.add_argument('--proof', required=True)
p.add_argument('--p3-center', type=float, nargs=2, metavar=('X', 'Y'))
a = p.parse_args()
r=b.session();m=json.loads((r/'manifest.json').read_text());proof=json.loads((r/a.proof).read_text())
if not proof['passed'] or proof['map_id']!=m['map_id'] or proof['session_id']!=m['session_id'] or time.time()-proof['at']>180:raise RuntimeError('fresh qualified current-map proof required')
health_path = m['robot_runtime'] + '/robot_health.json'
robot_now, h = json.loads(b.remote_python(
    'import json, pathlib, time; '
    'h=json.loads(pathlib.Path('+repr(health_path)+').read_text()); '
    'print(json.dumps([time.time(), h]))'))
if not 0 <= robot_now-h['stamp'] <= 3 or h['last']['/trace/gate_state']['armed'] or any(x[1]!=0 for x in h['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('fresh parked state required')
def comp(a,p):
 c,s=math.cos(a[2]),math.sin(a[2]);return [a[0]+c*p[0]-s*p[1],a[1]+s*p[0]+c*p[1],math.atan2(math.sin(a[2]+p[2]),math.cos(a[2]+p[2]))]
def inv(a):
 c,s=math.cos(a[2]),math.sin(a[2]);return [-c*a[0]-s*a[1],s*a[0]-c*a[1],-a[2]]
tf=comp(proof['pose'],inv(proof['current_odom']));sa=m['site_from_map'];so=comp(sa,tf);tag=str(time.time_ns());b.save(r/('manifest_before_anchor_refresh_'+tag+'.json'),m)
for name in ('navigation','localization'):b.end_group(name)
region=json.loads((b.ROOT/'autonomy_region.json').read_text());corners=[comp(inv(so),v+[0.])[:2] for v in ([0.,0.],[3.,0.],[3.,4.],[0.,4.])]
region.update(site_from_odom=so,site_polygon_odom=corners,xmin=min(v[0] for v in corners),xmax=max(v[0] for v in corners),ymin=min(v[1] for v in corners),ymax=max(v[1] for v in corners),written_at=time.time())
if 'allowed_polygon' in region:region['allowed_polygon']=corners
zones = region.get('navigation_keepouts_odom', [])
if a.p3_center is not None:
 center_x, center_y = a.p3_center
 half_size = 0.20
 zone = {
  'id': 'P3_region_planning_keepout',
  'site_center': a.p3_center,
  'half_size': [half_size, half_size],
  'site_square': [center_x-half_size, center_y-half_size,
                  center_x+half_size, center_y+half_size],
  'basis': '20 cm observation region keepout',
  'session_id': m['session_id'],
 }
 zones = [existing for existing in zones if existing['id'] != zone['id']] + [zone]
 region['navigation_keepouts_odom'] = zones
for z in zones:
 z['pose'] = comp(inv(so), z['site_center'] + [0.0])
b.save(b.ROOT/'autonomy_region.json',region)
b.remote_python("import pathlib;p=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/autonomy_region.json');p.write_text("+repr(json.dumps(region,ensure_ascii=False,indent=2))+")")
lp=pathlib.Path(m['localization_launch']);text=lp.read_text();start=text.index('arguments=')+len('arguments=');end=text.index('),',start);text=text[:start]+repr(['--x',str(tf[0]),'--y',str(tf[1]),'--z','0','--yaw',str(tf[2]),'--frame-id','map','--child-frame-id','odom'])+text[end:];lp.write_text(text);py_compile.compile(str(lp),doraise=True)
for f in (r/'observation_points').glob('*.json'):
 v=json.loads(f.read_text())
 if (v.get('id') in ('P1A', 'P1B', 'P2A', 'P2B', 'P3A', 'P3B') and v.get('frame') == 'map'
     and (v.get('map_id'), v.get('session_id')) == (m['map_id'], m['session_id'])):
  v['odom_pose']=comp(inv(tf),v['pose']);b.save(f,v)
m.update(fixed_local_map_anchor=tf,current_site_from_odom=so,user_site_region=region,P1_navigation_keepout=region.get('navigation_keepouts_odom',[None])[0],localization_max_range_m=proof['range_m'],static_check_passed=False,motion_permitted=False,last_parked_map_pose_proof=str(r/a.proof));b.save(r/'manifest.json',m)
b.save(r/('parked_anchor_refresh_'+tag+'.json'),{'proof':str(r/a.proof),'map_from_odom':tf,'site_from_odom':so,'no_motion':True})
b.spawn('localization',['ros2','launch',str(lp)]);b.spawn('navigation',['ros2','launch',str(m.get('navigation_launch') or r/'current_epoch_navigation.launch.py')]);print(json.dumps({'map_from_odom':tf,'no_motion':True,'fresh_static_check_required':True}))
