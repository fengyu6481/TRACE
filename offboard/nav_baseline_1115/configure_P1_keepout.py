"""Explicit target-region planning constraint for depth-invisible P1 box.

Not a claim of a sensed obstacle or a measured box size. Does not arm/move.
"""
import json,math,pathlib,time,py_compile
import baseline as b
r=b.session();m=json.loads((r/'manifest.json').read_text());h=json.loads(b.remote('cat '+m['robot_runtime']+'/robot_health.json;'))
if abs(time.time()-h['stamp'])>3 or h['last']['/trace/gate_state']['armed'] or any(x[1]!=0 for x in h['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('must remain parked')
source=b.ROOT/'trace_autonomy/trace_autonomy/bounded_map.py';text=source.read_text();backup=r/'bounded_map_before_P1_keepout.py'
if not backup.exists():backup.write_text(text)
needle='            arr=np.asarray(m.data,dtype=np.int8).reshape(h,w).copy();arr[outside]=100\n'
insert='''            # Explicit planning constraints, separate from sensed occupancy.
            # Odom coordinates preserve the user site binding in this epoch.
            for zone in b.get('navigation_keepouts_odom',[]):
                zx,zy,za=zone['pose'];hx,hy=zone['half_size']
                dx=x-zx;dy=y-zy
                lx=np.cos(za)*dx+np.sin(za)*dy
                ly=-np.sin(za)*dx+np.cos(za)*dy
                arr[(np.abs(lx)<=hx)&(np.abs(ly)<=hy)]=100
'''
if insert not in text:
 if needle not in text:raise RuntimeError('unexpected bounded-map source')
 source.write_text(text.replace(needle,needle+insert))
py_compile.compile(str(source),doraise=True)
anchor=json.loads((r/'site_anchor_current.json').read_text());a=anchor['site_from_odom'];c,s=math.cos(a[2]),math.sin(a[2]);dx,dy=1.-a[0],3.-a[1];pose=[c*dx+s*dy,-s*dx+c*dy,-a[2]]
config=b.ROOT/'autonomy_region.json';region=json.loads(config.read_text());b.save(r/'region_before_P1_keepout.json',region)
zone={'id':'P1_target_region_planning_keepout','pose':pose,'half_size':[.15,.20],'site_center':[1.,3.],'site_rectangle':[.85,2.8,1.15,3.2],'basis':'explicit planning exclusion around user-specified target region; not a sensed obstacle or independently measured box extent','registered_at':time.time(),'session_id':m['session_id']}
region['navigation_keepouts_odom']=[zone];b.save(config,region);b.save(r/'P1_navigation_keepout.json',zone)
m['P1_navigation_keepout']=zone;m['static_check_passed']=False;m['motion_permitted']=False;b.save(r/'manifest.json',m)
for name in ('navigation','localization'):b.end_group(name)
b.spawn('localization',['ros2','launch',str(r/'current_epoch_localization.launch.py')]);b.spawn('navigation',['ros2','launch',str(r/'current_epoch_navigation.launch.py')])
print(json.dumps({'keepout':zone,'source':str(source),'no_motion':True}))
