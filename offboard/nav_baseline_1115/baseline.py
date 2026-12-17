"""Bounded, explicit TRACE baseline stages. Starting never arms the chassis."""
import argparse, base64, collections, hashlib, json, math, os, pathlib, shlex
import signal, sqlite3, subprocess, sys, time, uuid

ROOT = pathlib.Path('/home/ubuntu/ros2_ws/src/trace')
BASE = pathlib.Path('/mnt/e/robot engineer/TRACE/offboard/data/nav_baseline_1115')
TOOLS = pathlib.Path(__file__).parent
LOCALIZATION_RANGE = 3.0
ODOMETRY_RANGE = 4.0
MAPPING_RANGE = 8.0
SSH = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
       os.environ.get('TRACE_JETAUTO_HOST', 'jetauto')]
REMOTE_ENV = 'source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=49 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; '

def remote(script, timeout=25, attempts=3):
    # The ssh leg hops through the Windows OpenSSH client, which occasionally needs 20-30 s to
    # spawn. A transport hiccup must not abort a mission halfway across the field, so the call
    # is retried with a longer budget instead of surfacing TimeoutExpired to the caller.
    cmd = 'docker exec -i -u ubuntu -w /home/ubuntu/ros2_ws jetauto /bin/bash --noprofile --norc -s'
    for attempt in range(1, attempts+1):
        try:
            result = subprocess.run(SSH + [cmd], input=REMOTE_ENV + script + '\n', text=True,
                                    capture_output=True, timeout=timeout*attempt)
            break
        except subprocess.TimeoutExpired:
            if attempt == attempts: raise
    if result.returncode: raise RuntimeError('remote: '+result.stdout+result.stderr)
    return result.stdout

def remote_python(code, timeout=25):
    return remote('python3 - <<\'PY\'\n'+code+'\nPY', timeout)

def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2))

def session():
    return pathlib.Path((BASE/'active_session.txt').read_text().strip())

def prepare():
    BASE.mkdir(parents=True, exist_ok=True)
    out = BASE/time.strftime('%Y%m%d_%H%M%S')
    out.mkdir(); (BASE/'active_session.txt').write_text(str(out))
    subprocess.run(['tar','-czf',str(out/'computer_source_before.tgz'),'-C',str(ROOT),
                    'trace_autonomy','robot_adapter/bringup_validation','autonomy_region.json'],check=True)
    report = {'session_id':uuid.uuid4().hex,'started_at':time.time(),
              'phase':'P0','movement_requested':False,'site':{'A':'physical marker, user confirms aligned',
              'B':'1.14 m ahead, user measured paper centers'},
              'physical_A_binding_valid':True,'physical_A_confirmation':'user explicitly aligned chassis center between wheel axles to A, heading B after first trial correction',
              'source':'WSL actual runtime','source_hashes':{},'clock':'robot clock via SSH bridge',
              'localization_max_range_m':LOCALIZATION_RANGE,'odometry_max_range_m':ODOMETRY_RANGE,
              'speed_limits':{'linear':0.06,'angular':0.18},'goal_timeout':120,
              'single_stage_preparation_timeout':60,'software_low_voltage_inhibit':False}
    for p in (ROOT/'trace_autonomy').rglob('*'):
        if p.is_file() and '__pycache__' not in str(p):
            report['source_hashes'][str(p.relative_to(ROOT))]=hashlib.sha256(p.read_bytes()).hexdigest()
    report['robot_inspection']=remote('id; ps -eo pid,args; cat src/trace/autonomy_region.json; df -h /home/ubuntu;')
    report['robot_backup']=remote('mkdir -p src/trace/backups/nav_baseline_1115; tar -czf src/trace/backups/nav_baseline_1115/source_before_'+report['session_id']+'.tgz -C src/trace trace_autonomy autonomy_region.json;')
    save(out/'manifest.json',report)
    save(out/'site.json',{'A':[0.,0.,0.],'B':[1.14,0.,0.],'distance_m':1.14,'physical_A_binding_valid':True,
                         'source':'explicit user alignment after photo correction; user measured A/B centers 1.14m'})
    print('SESSION',out)

def inventory():
    for p in pathlib.Path('/mnt/e/robot engineer/TRACE/offboard/data/trials').glob('*/sensors.sqlite3'):
        con=sqlite3.connect('file:'+str(p)+'?mode=ro',uri=True)
        print(p.parent.name,list(con.execute('select topic,count(*) from samples group by topic')))
        con.close()

def diagnose_robot():
    print(remote_python('''import rclpy,time,json,collections
from sensor_msgs.msg import Image,CompressedImage
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=rclpy.create_node('baseline_camera_diagnosis');counts=collections.Counter()
topics=[('/depth_cam/rgb/image_native/compressed',CompressedImage),('/depth_cam/rgb/image_raw/compressed',CompressedImage),('/depth_cam/rgb/image_raw',Image),('/depth_cam/depth/image_raw',Image)]
subs=[n.create_subscription(t,k,lambda m,k=k:counts.update([k]),qos_profile_sensor_data) for k,t in topics]
end=time.monotonic()+8
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
print(json.dumps(dict(counts=dict(counts),publishers={k:[x.node_name for x in n.get_publishers_info_by_topic(k)] for k,t in topics},nodes=n.get_node_names())))
n.destroy_node();rclpy.try_shutdown()''',timeout=30))

def diagnose_depth(robot=False):
    script='''import rclpy,time,json,collections,numpy as np
from sensor_msgs.msg import Image,CompressedImage,PointCloud2,CameraInfo
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
from rclpy.parameter import Parameter
rclpy.init();n=rclpy.create_node('baseline_depth_timing',parameter_overrides=[Parameter('use_sim_time',value=SIM)])
topics=TOPICS
rows=collections.defaultdict(list)
def cb(k,m):
 st=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 rows[k].append([time.monotonic(),st,n.get_clock().now().nanoseconds*1e-9-st])
subs=[]
for topic,typ in topics:
 for rel in ('best_effort','reliable'):
  q=qos_profile_sensor_data if rel=='best_effort' else QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE)
  subs.append(n.create_subscription(typ,topic,lambda m,k=topic+' '+rel:cb(k,m),q))
end=time.monotonic()+12
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.005)
out={}
for k,v in rows.items():
 ar=np.array(v);stamp=np.unique(ar[:,1]);gap=np.diff(stamp);recv=np.diff(ar[:,0])
 out[k]=dict(count=len(v),unique_stamps=len(stamp),stamp_gap_max=float(gap.max()) if len(gap) else None,receive_gap_max=float(recv.max()) if len(recv) else None,age_p95=float(np.percentile(ar[:,2],95)))
print(json.dumps(out));n.destroy_node();rclpy.try_shutdown()'''
    if robot:
        script=script.replace('SIM','False').replace('TOPICS',"[('/depth_cam/depth/image_raw',Image),('/depth_cam/depth/camera_info',CameraInfo),('/depth_cam/rgb/image_native/compressed',CompressedImage)]")
        print(remote_python(script,timeout=35))
    else:
        script=script.replace('SIM','True').replace('TOPICS',"[('/trace/capture/depth/image_raw',Image),('/trace/depth/image_raw',Image),('/trace/depth/points',PointCloud2)]")
        subprocess.run([sys.executable,'-c',script],check=True)

def capture():
    import rclpy
    from sensor_msgs.msg import CompressedImage
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init();n=rclpy.create_node('baseline_scene_capture');frames=[]
    sub=n.create_subscription(CompressedImage,'/trace/capture/rgb/compressed',lambda m:frames.append(m),qos_profile_sensor_data)
    end=time.monotonic()+8
    while not frames and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
    if not frames:raise RuntimeError('no fresh RGB frame')
    m=frames[-1];path=session()/('scene_'+str(time.time_ns())+'.jpg');path.write_bytes(bytes(m.data))
    save(path.with_suffix('.json'),{'acquisition_stamp':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'frame_id':m.header.frame_id,'format':m.format})
    n.destroy_node();rclpy.try_shutdown();print(path)

def configure_goal():
    import yaml
    p=ROOT/'trace_autonomy/config/nav2.yaml';cfg=yaml.safe_load(p.read_text())
    params=cfg['controller_server']['ros__parameters']['general_goal_checker']
    previous=params['xy_goal_tolerance'];params['xy_goal_tolerance']=.05
    p.write_text(yaml.safe_dump(cfg,sort_keys=False))
    save(session()/'goal_tolerance_change.json',{'previous':previous,'current':.05,
        'reason':'short 0.30m target must require substantial motion; fixed for all subsequent goals in this session',
        'linear_speed_unchanged':.06,'angular_limit_unchanged':.18})
    print('GOAL_POSITION_TOLERANCE_5CM',previous)

def spawn(name, cmd):
    out=session();env=os.environ.copy();env['TRACE_RUNTIME_DIR']=str(out)
    env['TRACE_DATA_DIR']='/mnt/e/robot engineer/TRACE/offboard/data'
    p=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=open(out/(name+'.log'),'a'),
                       stderr=subprocess.STDOUT,start_new_session=True,env=env)
    save(out/(name+'.process.json'),{'pid':p.pid,'cmd':cmd,'started':time.time()})
    return p

def prepare_recovery():
    previous=session();old=json.loads((previous/'manifest.json').read_text())
    if not old.get('motion_arm_attempted') or old.get('baseline_acceptance_complete'):
        raise RuntimeError('no interrupted motion session to recover')
    proof_dir=previous/'replay_20261115_193152_range_3.0_candidate'
    proof=json.loads((proof_dir/'result.json').read_text())
    checkpoint=proof_dir/'reference_checkpoint.npz'
    if proof.get('faults') or proof.get('rejected') or proof.get('published',0)<800 or not checkpoint.exists():
        raise RuntimeError('saved odometry checkpoint has not passed replay qualification')
    region=json.loads((previous/'region.json').read_text())
    reference=pathlib.Path(old['reference_manifest'])
    map_meta=json.loads(reference.read_text())
    if map_meta.get('map_id')!=old.get('map_id'):raise RuntimeError('reference map identity mismatch')
    remote_state=remote("ps -eo args; test ! -e src/trace/data/localization_fault.json && echo NO_ROBOT_FAULT")
    if 'NO_ROBOT_FAULT' not in remote_state:raise RuntimeError('robot localization fault remains latched')
    if any(k in remote_state for k in ['lib/trace_autonomy/velocity_gate','lib/ros_robot_controller/ros_robot_controller','trace_autonomy/robot_offboard.launch.py']):
        raise RuntimeError('robot runtime is still active; stop and inspect before recovery')
    seed=proof.get('final_pose')
    if not seed or len(seed)!=3:raise RuntimeError('checkpoint pose is invalid')
    out=BASE/(time.strftime('%Y%m%d_%H%M%S')+'_recovery');out.mkdir(parents=True,exist_ok=False)
    recovery_map=dict(map_meta);recovery_map['final_pose']=seed
    recovery_map['initialization_basis']='saved checkpoint near interrupted turn; approximate physical placement; AMCL scan match required before any motion'
    save(out/'recovery_map_manifest.json',recovery_map)
    robot_runtime=f"/home/ubuntu/ros2_ws/src/trace/data/nav_baseline_1115/{uuid.uuid4().hex}"
    report={'session_id':uuid.uuid4().hex,'started_at':time.time(),'phase':'recovery_relocalization',
        'movement_requested':False,'physical_A_binding_valid':False,
        'physical_A_confirmation':'not confirmed; current pose is near interrupted turn, never treat as A',
        'recovery_mode':True,'recovery_from':str(previous),'recovery_checkpoint':str(checkpoint),
        'recovery_seed_pose':seed,'reference_manifest':str(out/'recovery_map_manifest.json'),
        'map_id':old['map_id'],'site_version':old.get('site_version'),'region_version':old.get('region_version'),
        'frozen_version':old.get('frozen_version'),'computer_domain':48,'robot_domain':49,
        'robot_runtime':robot_runtime,'motion_arm_attempted':False,'baseline_acceptance_complete':False,
        'recovery_checkpoint_replay':{'faults':0,'rejected':0,'published':proof['published']},
        'recovery_requires_fresh_static_map_check':True}
    for key in ('speed_limits','goal_timeout','localization_max_range_m','normal_span_repair','odometry_repair'):
        if key in old:report[key]=old[key]
    save(out/'manifest.json',report)
    (BASE/'active_session.txt').write_text(str(out))
    region['session_id']=report['session_id'];region['region_version']=report['region_version']
    save(out/'region.json',region);save(ROOT/'autonomy_region.json',region)
    subprocess.run(['tar','-czf',str(out/'computer_source_before_recovery.tgz'),'-C',str(ROOT),
        'trace_autonomy','robot_adapter/bringup_validation','autonomy_region.json'],check=True)
    print('RECOVERY_SESSION',out,'POSE_SEED',seed,flush=True)

def require_exclusive_hardware():
    result=subprocess.run(SSH+['systemctl is-active start_app_node.service'],capture_output=True,text=True,timeout=12)
    state=result.stdout.strip()
    if state!='inactive':raise RuntimeError('factory hardware service must be inactive before ROS2 takeover; observed '+repr(state))
    return state

def sensors_ready(robot_health, bridge_health, now):
    if now-robot_health.get('stamp',0)>3 or now-bridge_health.get('stamp',0)>3:return False
    recent=robot_health.get('last',{})
    for topic in ('/scan_raw','/ros_robot_controller/imu_raw','/ros_robot_controller/battery'):
        limit=2. if topic.endswith('/battery') else .5
        age=now-recent.get(topic,{}).get('time',0)
        if not 0<=age<=limit:return False
    counts=bridge_health.get('topic_counts',{})
    return all(counts.get(key,0)>0 for key in ('scan','rgb','depth','info','static'))

def start_tunnels():
    keeper=ROOT/'robot_adapter/bringup_validation/baseline_tunnel_keeper.py'
    if not keeper.exists():raise RuntimeError('persistent tunnel keeper missing')
    # A retained Windows WSL owner keeps interop ProxyCommand alive after exit.
    command="$p=Start-Process -FilePath 'C:/Windows/System32/wsl.exe' -ArgumentList @('-d','TRACE-Humble','-u','root','--','python3','"+str(keeper)+"') -WindowStyle Hidden -PassThru; $p.Id"
    encoded=base64.b64encode(command.encode('utf-16-le')).decode()
    result=subprocess.run(['/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe','-NoProfile','-NonInteractive','-EncodedCommand',encoded],text=True,errors='replace',capture_output=True,timeout=12)
    if result.returncode:raise RuntimeError('persistent tunnel start failed: '+result.stderr)
    end=time.monotonic()+8
    while time.monotonic()<end:
        try:
            entries=[json.loads((session()/(name+'.process.json')).read_text()) for name in ('tunnel','tunnel_images')]
            if all(time.time()-x['started']<10 and pathlib.Path('/proc/'+str(x['pid'])).exists() for x in entries):return
        except (FileNotFoundError,json.JSONDecodeError):pass
        time.sleep(.2)
    raise RuntimeError('persistent tunnel process registration timeout')

def start():
    out=session();meta=json.loads((out/'manifest.json').read_text());sid=meta['session_id']
    factory_state=require_exclusive_hardware()
    save(out/('hardware_preflight_'+str(time.time_ns())+'.json'),{'factory_service':factory_state,'checked_at':time.time()})
    recovery=bool(meta.get('recovery_mode'))
    fresh_mapping = bool(meta.get('fresh_mapping_origin_confirmed') and meta.get('mapping_region'))
    if not recovery and not fresh_mapping and meta.get('physical_A_binding_valid') is False:raise RuntimeError('physical A binding invalid; create new confirmed-origin session')
    if recovery and (not pathlib.Path(meta.get('recovery_checkpoint','')).exists() or not meta.get('recovery_seed_pose')):
        raise RuntimeError('recovery checkpoint/pose missing')
    if meta.get('motion_arm_attempted'):
        raise RuntimeError('this session may have moved: a new explicit physical A alignment/session is required before resetting odom')
    if (ROOT/'data/localization_fault.json').exists():raise RuntimeError('preserve localization fault; diagnose before restarting')
    processes=subprocess.check_output(['ps','-eo','args'],text=True)
    if any(k in processes for k in ['trace_autonomy/offboard_bridge','-m trace_autonomy.line_odometry','trace_autonomy/velocity_gate']):
        raise RuntimeError('existing TRACE processes; use stop and inspect')
    if fresh_mapping:
        region = dict(meta['mapping_region'])
        if region.get('session_id') != sid: raise RuntimeError('mapping region session mismatch')
    elif recovery:
        region=json.loads((out/'region.json').read_text())
        if region.get('session_id')!=sid:raise RuntimeError('recovery region session mismatch')
    else:
        region={'confirmed':True,'frame':'odom','xmin':-.5,'xmax':4.,'ymin':-1.,'ymax':4.,
                'robot_radius':.30,'session_id':sid,'region_version':meta.get('site_version','A_1115_v1'),
                'known_initial_footprint':{'x':0.,'y':0.,'radius':.30,'basis':'physical chassis occupied A during static map acquisition'},
                'source':'user confirmed A aligned, forward4 back0.5 left4 right1; fresh odom session at A',
                'footprint_basis':'user measured full length0.30m width0.26m; conservative circumscribed radius0.30m'}
    save(out/'region.json',region)
    # Retain the owning source backup before registering the new physical origin.
    save(ROOT/'autonomy_region.json',region)
    bounded=ROOT/'trace_autonomy/trace_autonomy/bounded_map.py'
    text=bounded.read_text()
    needle="arr[selfmask & (arr<0)]=0"
    if 'known_initial_footprint' not in text:
        text=text.replace(needle,"""arr[selfmask & (arr<0)]=0
                # Preserve only the physically verified initial self area for return goals.
                initial=b.get('known_initial_footprint')
                if initial:
                    rr=float(initial['radius'])+m.info.resolution/math.sqrt(2)
                    initialmask=((x-float(initial['x']))**2+(y-float(initial['y']))**2<rr**2)&~outside
                    arr[initialmask & (arr<0)]=0""")
        bounded.write_text(text)
    payload=base64.b64encode((TOOLS/'robot_monitor.py').read_bytes()).decode()
    region64=base64.b64encode(json.dumps(region).encode()).decode()
    code=f'''import pathlib,subprocess,os,json,base64
r=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/data/nav_baseline_1115/{sid}');r.mkdir(parents=True,exist_ok=True)
root=pathlib.Path('/home/ubuntu/ros2_ws/src/trace')
if (root/'data/localization_fault.json').exists():raise RuntimeError('robot fault remains latched')
ps=subprocess.check_output(['ps','-eo','args'],text=True)
if any(k in ps for k in ['lib/trace_autonomy/velocity_gate','lib/ros_robot_controller/ros_robot_controller']):raise RuntimeError('existing robot control instance')
(root/'autonomy_region.json').write_bytes(base64.b64decode('{region64}'))
(r/'robot_monitor.py').write_bytes(base64.b64decode('{payload}'))
gate=root/'trace_autonomy/trace_autonomy/velocity_gate.py'
txt=gate.read_text();old='v = min(0.08, max(0.0, self.command.linear.x))'
if old in txt:gate.write_text(txt.replace(old,'v = min(0.06, max(0.0, self.command.linear.x))'))
launch=root/'trace_autonomy/launch/robot_offboard.launch.py'
text=launch.read_text()
if "'TRACE_CAMERA_NATIVE_JPEG':'1'" not in text:
 text=text.replace("'TRACE_CAMERA_FRAME_STRIDE':'4'","'TRACE_CAMERA_FRAME_STRIDE':'4','TRACE_CAMERA_NATIVE_JPEG':'1'")
 launch.write_text(text)
# The 640x480 depth message must have a reliable publisher/subscriber pair.
text=launch.read_text().replace("'depth_qos':'SENSOR_DATA'","'depth_qos':'DEFAULT'")
launch.write_text(text)
bridge=root/'trace_autonomy/trace_autonomy/offboard_bridge.py'
text=bridge.read_text()
old="self.qstatic if key=='static' else self.q,raw=True"
new="self.qstatic if key=='static' else self.qdepth if key=='depth' else self.q,raw=True"
if old in text:bridge.write_text(text.replace(old,new))
env=os.environ.copy();env['TRACE_RUNTIME_DIR']=str(r)
def run(name,cmd):
 p=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=open(r/(name+'.log'),'a'),stderr=subprocess.STDOUT,start_new_session=True,env=env)
 (r/(name+'.process.json')).write_text(json.dumps(dict(pid=p.pid,cmd=cmd)))
run('hardware',['ros2','launch','trace_autonomy','robot_offboard.launch.py'])
run('robot_monitor',['python3','-u',str(r/'robot_monitor.py'),str(r)])
print(json.dumps(dict(runtime=str(r),domain=49,armed=False)))'''
    print(remote_python(code,timeout=35),flush=True)
    meta['robot_runtime']=f'/home/ubuntu/ros2_ws/src/trace/data/nav_baseline_1115/{sid}'
    meta['region_version']=region['region_version'];meta['origin']=meta['recovery_seed_pose'] if recovery else [0.,0.,0.]
    meta['origin_basis']='current chassis pose and heading; new mapping origin, unrelated to prior A' if fresh_mapping else 'saved odom frame; approximate recovered pose, not physical A' if recovery else 'confirmed physical A'
    save(out/'manifest.json',meta)
    start_tunnels()
    spawn('computer_bridge',['ros2','run','trace_autonomy','offboard_bridge','--role','computer','--port','28765'])
    end=time.monotonic()+45
    while time.monotonic()<end:
        try:
            h=json.loads((out/'computer_bridge_health.json').read_text())
            if time.time()-h['stamp']<3 and h['connected'] and h['image_connected'] and h['clock_offset'] is not None and h['clock_rtt']<.1:break
        except (FileNotFoundError,json.JSONDecodeError):pass
        time.sleep(.2)
    else:raise RuntimeError('sensor link clock timeout; disarmed')
    end=time.monotonic()+35
    while time.monotonic()<end:
        query="import json,pathlib,time;r=pathlib.Path("+repr(meta['robot_runtime'])+");d={k:json.loads((r/k).read_text()) if (r/k).exists() else {} for k in ('robot_health.json','robot_bridge_health.json')};d['now']=time.time();print(json.dumps(d))"
        state=json.loads(remote_python(query,timeout=12))
        robot_health=state['robot_health.json'];bridge_health=state['robot_bridge_health.json']
        if sensors_ready(robot_health,bridge_health,state['now']):
            save(out/'sensor_startup_acceptance.json',state);break
        time.sleep(1)
    else:raise RuntimeError('hardware sensor data timeout; disarmed; inspect hardware.log')
    spawn('image_processing',['ros2','run','trace_autonomy','image_processing','--ros-args','-p','use_sim_time:=true'])
    line_cmd=['python3','-m','trace_autonomy.line_odometry','--ros-args','-p','use_sim_time:=true','-p','max_range:='+str(meta.get('odometry_max_range_m',ODOMETRY_RANGE))]
    if recovery:line_cmd.extend(['-p','reference_checkpoint:='+meta['recovery_checkpoint']])
    spawn('line_odometry',line_cmd)
    spawn('odom_guard',['ros2','run','trace_autonomy','laser_odom_guard','--ros-args','-p','use_sim_time:=true','-p','input_topic:=/trace/line/odom'])
    spawn('scan_sync',['ros2','run','trace_autonomy','scan_sync','--ros-args','-p','use_sim_time:=true'])
    spawn('depth_obstacles',['ros2','run','trace_autonomy','depth_obstacles','--ros-args','-p','use_sim_time:=true'])
    print('SENSORS_STARTED_DISARMED',out,flush=True)

def service_stop():
    import rclpy
    from std_srvs.srv import Trigger
    from action_msgs.srv import CancelGoal
    rclpy.init();n=rclpy.create_node('baseline_explicit_stop');c=n.create_client(Trigger,'/trace/stop')
    cancel=n.create_client(CancelGoal,'/navigate_to_pose/_action/cancel_goal')
    cancel_result={'available':cancel.wait_for_service(timeout_sec=.5)}
    if cancel_result['available']:
        f=cancel.call_async(CancelGoal.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=3)
        cancel_result['return_code']=f.result().return_code if f.done() else None
    result={'available':c.wait_for_service(timeout_sec=4)}
    result['cancel']=cancel_result
    if result['available']:
        f=c.call_async(Trigger.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=5)
        res=f.result() if f.done() else None
        result.update(success=bool(res and res.success),message=res.message if res else 'timeout')
    n.destroy_node();rclpy.try_shutdown();save(session()/('stop_'+str(time.time_ns())+'.json'),result)
    print('STOP',json.dumps(result),flush=True);return result

def freeze():
    import shutil
    out=session();metadata=json.loads((out/'manifest.json').read_text())
    if metadata.get('frozen_version'):
        old=metadata['frozen_version'];save(out/('manifest_'+old+'.json'),metadata)
        if (out/'computer_source_frozen.tgz').exists():shutil.copyfile(out/'computer_source_frozen.tgz',out/('computer_source_'+old+'.tgz'))
    metadata['frozen_at']=time.time();metadata['freeze_revision']=metadata.get('freeze_revision',1)+1
    metadata['frozen_version']='baseline_1115_'+time.strftime('%H%M%S')+'_'+hashlib.sha256((ROOT/'trace_autonomy/config/nav2.yaml').read_bytes()).hexdigest()[:8]
    metadata['computer_domain']=48;metadata['robot_domain']=49
    metadata['source_hashes']={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
        for p in (ROOT/'trace_autonomy').rglob('*') if p.is_file() and '__pycache__' not in str(p)}
    metadata['tool_hashes']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in TOOLS.glob('*') if p.is_file()}
    metadata['robot_source_hashes']=json.loads(remote_python('''import json,hashlib,pathlib
r=pathlib.Path('/home/ubuntu/ros2_ws/src/trace')
print(json.dumps({str(p.relative_to(r)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (r/'trace_autonomy').rglob('*') if p.is_file() and '__pycache__' not in str(p)}))'''))
    metadata['stop_chain']='cancel Nav2 then /trace/stop disarm then verify vehicle driver/motor zero; watchdog 0.3s'
    metadata['TF_owners']={'computer odom->base':'laser_odom_guard fed only /trace/line/odom',
        'computer map->odom':'AMCL during navigation; SLAM only while auxiliary mapping',
        'robot odom->base':'single checked offboard pose guard; separate ROS domain'}
    save(out/'manifest.json',metadata)
    subprocess.run(['tar','-czf',str(out/'computer_source_frozen.tgz'),'-C',str(ROOT),'trace_autonomy','robot_adapter/bringup_validation','autonomy_region.json'],check=True)
    (out/'robot_frozen_manifest.txt').write_text(remote('tar -czf '+metadata['robot_runtime']+'/source_frozen.tgz -C src/trace trace_autonomy autonomy_region.json; sha256sum '+metadata['robot_runtime']+'/source_frozen.tgz;'))
    print('FROZEN',metadata['frozen_version'],flush=True)

def record(seconds=300):
    end_group('recorder')
    return spawn('recorder',['python3','-u',str(ROOT/'robot_adapter/bringup_validation/record_offboard_trial.py'),
                              '--seconds',str(seconds),'--root',str(session()/'trials')])

def end_group(name):
    p=session()/(name+'.process.json')
    if not p.exists():return
    pid=json.loads(p.read_text())['pid']
    try:os.killpg(pid,signal.SIGINT)
    except ProcessLookupError:return
    end=time.monotonic()+6
    while time.monotonic()<end:
        try:
            if pathlib.Path(f'/proc/{pid}/stat').read_text().split()[2]=='Z':return
        except FileNotFoundError:return
        time.sleep(.1)
    try:os.killpg(pid,signal.SIGTERM)
    except ProcessLookupError:pass

def mapping():
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from nav_msgs.msg import OccupancyGrid
    out=session();version=1+len(list(out.glob('map_v*')))
    mp=out/('map_v'+str(version));mp.mkdir(exist_ok=False)
    # AMCL and SLAM never own map->odom simultaneously.
    end_group('navigation');end_group('localization')
    record(120)
    import yaml
    cfg=yaml.safe_load((ROOT/'trace_autonomy/config/slam.yaml').read_text())
    cfg['slam_toolbox']['ros__parameters'].update(minimum_travel_distance=0.,minimum_travel_heading=0.,do_loop_closing=False,max_laser_range=MAPPING_RANGE)
    (mp/'static_mapping.yaml').write_text(yaml.safe_dump(cfg))
    spawn('mapping',['ros2','run','slam_toolbox','async_slam_toolbox_node','--ros-args',
                     '--params-file',str(mp/'static_mapping.yaml')])
    rclpy.init();n=rclpy.create_node('baseline_reference_map_capture',parameter_overrides=[Parameter('use_sim_time',value=True)])
    grids=[];q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    sub=n.create_subscription(OccupancyGrid,'/map',lambda m:grids.append(m),q)
    end=time.monotonic()+30
    while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
    if not grids:raise RuntimeError('map capture timed out')
    m=grids[-1];save(mp/'raw_grid.json',{'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,
        'origin':[m.info.origin.position.x,m.info.origin.position.y],'data':list(m.data)})
    result=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',str(mp/'raw'),
        '--ros-args','-p','use_sim_time:=true','-p','map_subscribe_transient_local:=true'],capture_output=True,text=True,timeout=30)
    (mp/'save.log').write_text(result.stdout+result.stderr)
    if result.returncode or not (mp/'raw.yaml').exists():raise RuntimeError('map save failed '+result.stdout+result.stderr)
    n.destroy_node();rclpy.try_shutdown();end_group('mapping');end_group('recorder')
    manifest={'map_id':uuid.uuid4().hex,'raw_map_yaml':str(mp/'raw.yaml'),'final_pose':[0.,0.,0.],
              'A_pose':[0.,0.,0.],'created_at':time.time(),'mode':'stationary_auxiliary_lidar_reference',
              'not_autonomous_mapping_acceptance':True,'region_version':json.loads((out/'region.json').read_text())['region_version'],
              'static_multiscan_accumulation_seconds':30,'localization_max_range_m':LOCALIZATION_RANGE,'mapping_max_range_m':MAPPING_RANGE,'hashes':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in mp.glob('raw.*')}}
    save(mp/'manifest.json',manifest)
    meta=json.loads((out/'manifest.json').read_text());meta['reference_manifest']=str(mp/'manifest.json');meta['map_id']=manifest['map_id'];save(out/'manifest.json',meta)
    print('REFERENCE_MAP_SAVED',json.dumps(manifest),flush=True)

def localize():
    out=session();meta=json.loads((out/'manifest.json').read_text());manifest=pathlib.Path(meta.get('reference_manifest',str(out/'map/manifest.json')))
    if not manifest.exists():raise RuntimeError('reference map missing')
    spawn('localization',['ros2','launch','trace_autonomy','localization.launch.py','manifest:='+str(manifest)])
    spawn('navigation',['ros2','launch','trace_autonomy','navigation.launch.py'])
    print('LOCALIZATION_NAVIGATION_START_REQUESTED_DISARMED',flush=True)

def stop():
    out=session()
    # No goal is created by start; cancel any task action before disarming when present.
    service_stop()
    report=[]
    for name in ['navigation','localization','mapping','recorder','depth_obstacles','scan_sync','odom_guard','line_odometry','image_processing','computer_bridge','tunnel','tunnel_images']:
        f=out/(name+'.process.json')
        if not f.exists():continue
        pid=json.loads(f.read_text())['pid']
        try:
            cmd=pathlib.Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0',b' ').decode()
            if not any(k in cmd for k in ['trace_autonomy','record_offboard_trial','baseline','ssh']):
                report.append({'name':name,'skipped':'identity mismatch'});continue
            os.killpg(pid,signal.SIGINT)
        except (FileNotFoundError,ProcessLookupError):continue
        end=time.monotonic()+5
        while pathlib.Path(f'/proc/{pid}').exists() and time.monotonic()<end:time.sleep(.1)
        try:os.killpg(pid,signal.SIGTERM)
        except ProcessLookupError:pass
        report.append({'name':name,'pid':pid,'signals_sent':True})
    meta=json.loads((out/'manifest.json').read_text())
    if meta.get('robot_runtime'):
        rr=meta['robot_runtime']
        print(remote_python(f'''import os,pathlib,signal,time,json
r=pathlib.Path({rr!r})
for name in ('camera_recovery','robot_monitor','robot_bridge','robot_odom_guard','reverse_gate','hardware'):
 f=r/(name+'.process.json')
 if not f.exists():continue
 pid=json.loads(f.read_text())['pid']
 try:
  cmd=pathlib.Path('/proc/'+str(pid)+'/cmdline').read_bytes()
  if not (b'trace_autonomy' in cmd or b'robot_monitor.py' in cmd or b'astra.launch.py' in cmd):continue
  os.killpg(pid,signal.SIGINT)
 except (FileNotFoundError,ProcessLookupError):continue
 time.sleep(1)
 try:os.killpg(pid,signal.SIGTERM)
 except ProcessLookupError:pass
print('ROBOT_GROUPS_STOPPED')'''))
    save(out/('shutdown_'+str(time.time_ns())+'.json'),report);print('STOPPED',report)

def check(seconds=60):
    import numpy as np,rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, Image, CameraInfo, PointCloud2, CompressedImage
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer,TransformListener
    rclpy.init();n=rclpy.create_node('baseline_static_check',parameter_overrides=[Parameter('use_sim_time',value=True)])
    rows=collections.defaultdict(list);poses=[];map_poses=[];gates=[];tf_sources=collections.defaultdict(set);latest_scan=None
    tf=Buffer();listener=TransformListener(tf,n)
    # Keep measured, acquisition-time map projections throughout the static
    # interval. One final noisy scan must not stand in for the whole minute.
    scan_samples=[];last_scan_sample_at=0.
    def cb(topic,m):
        nonlocal latest_scan
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        rows[topic].append([time.monotonic(),n.get_clock().now().nanoseconds*1e-9-stamp])
        if topic=='/odom':
            p=m.pose.pose.position;q=m.pose.pose.orientation;poses.append([p.x,p.y,2*math.atan2(q.z,q.w)])
        if topic=='/scan_raw':latest_scan=m
    spec=[('/scan_raw',LaserScan),('/trace/scan',LaserScan),('/odom',Odometry),('/trace/line/odom',Odometry),
          ('/trace/capture/rgb/compressed',CompressedImage),('/trace/capture/depth/image_raw',Image),
          ('/trace/rgb/image_raw',Image),('/trace/depth/image_raw',Image),('/trace/depth/points',PointCloud2),('/trace/rgb/camera_info',CameraInfo)]
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    subs=[n.create_subscription(t,k,lambda m,k=k:cb(k,m),
          QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE) if k in ('/trace/capture/depth/image_raw','/trace/depth/image_raw','/trace/depth/points') else qos_profile_sensor_data) for k,t in spec]
    subs.append(n.create_subscription(String,'/trace/gate_state',lambda m:gates.append(json.loads(m.data)),qos_profile_sensor_data))
    def tf_cb(m):
        for t in m.transforms:
            if t.child_frame_id in ('base_footprint','odom'):
                tf_sources[t.header.frame_id+'->'+t.child_frame_id].add('observed')
    subs.append(n.create_subscription(TFMessage,'/tf',tf_cb,100))
    start=time.monotonic();print('STATIC_CHECK_RUNNING',seconds,flush=True)
    try:
        while time.monotonic()-start<seconds:
            rclpy.spin_once(n,timeout_sec=.02)
            try:
                t=tf.lookup_transform('map','base_footprint',rclpy.time.Time()).transform;q=t.rotation
                map_poses.append([t.translation.x,t.translation.y,2*math.atan2(q.z,q.w)])
                if latest_scan and time.monotonic()-last_scan_sample_at>=.5:
                    st=tf.lookup_transform('map',latest_scan.header.frame_id,rclpy.time.Time.from_msg(latest_scan.header.stamp)).transform
                    sq=st.rotation;theta=2*math.atan2(sq.z,sq.w)
                    rr=np.asarray(latest_scan.ranges);aa=latest_scan.angle_min+np.arange(len(rr))*latest_scan.angle_increment+theta
                    good=np.isfinite(rr)&(rr>.3)&(rr<8.)
                    pts=np.column_stack((st.translation.x+rr[good]*np.cos(aa[good]),st.translation.y+rr[good]*np.sin(aa[good])))
                    scan_samples.append((latest_scan.header.stamp.sec+latest_scan.header.stamp.nanosec*1e-9,pts,rr[good]))
                    last_scan_sample_at=time.monotonic()
            except Exception:pass
        current_meta=json.loads((session()/'manifest.json').read_text())
        result={'seconds':time.monotonic()-start,'finished_at':time.time(),'topics':{},'nodes':n.get_node_names(),'gate_last':gates[-1] if gates else None,
                'session_id':current_meta.get('session_id'),'map_id':current_meta.get('map_id')}
        for topic,rs in rows.items():
            ar=np.array(rs);gaps=np.diff(ar[:,0]);result['topics'][topic]={
                'count':len(rs),'hz':len(rs)/result['seconds'],'age_p50':float(np.percentile(ar[:,1],50)),
                'age_p95':float(np.percentile(ar[:,1],95)),'age_max':float(ar[:,1].max()),
                'max_gap':float(gaps.max()) if len(gaps) else None}
        if poses:
            ps=np.array(poses);ps[:,2]=np.unwrap(ps[:,2]);result['pose_pp']=np.ptp(ps,axis=0).tolist();result['last_pose']=poses[-1]
        names=collections.Counter(result['nodes']);result['duplicates']={k:v for k,v in names.items() if v>1}
        publishers=[x.node_name for x in n.get_publishers_info_by_topic('/tf')]
        result['tf_topic_publishers']=publishers
        result['tf_publishers']={'map->odom':publishers.count('amcl'),'odom->base_footprint':publishers.count('trace_laser_odom_guard')}
        if current_meta.get('fixed_local_map_anchor'):
            static_publishers=[x.node_name for x in n.get_publishers_info_by_topic('/tf_static')]
            result['tf_static_topic_publishers']=static_publishers
            result['fixed_local_anchor_checked']=bool(publishers.count('amcl')==0 and static_publishers.count('trace_local_scan_anchor')==1)
            result['tf_publishers']['map->odom']=static_publishers.count('trace_local_scan_anchor')
            result['localization_mode']='session_only_measured_scan_anchor_plus_checked_odometry'
        result['tf_owner_check_basis']='publisher graph plus audited source: bridge forwards only camera dynamic frames'
        if map_poses:
            ps=np.array(map_poses);ps[:,2]=np.unwrap(ps[:,2]);result['map_pose_pp']=np.ptp(ps,axis=0).tolist();result['map_last_pose']=map_poses[-1]
            if latest_scan:
                from scipy.spatial import cKDTree
                meta=json.loads((session()/'manifest.json').read_text());reference=pathlib.Path(meta.get('reference_manifest',str(session()/'map/manifest.json')))
                if reference.exists():
                    mp=pathlib.Path(json.loads(reference.read_text())['raw_map_yaml']).parent
                    grid=json.loads((mp/'raw_grid.json').read_text());ar=np.array(grid['data']).reshape(grid['height'],grid['width'])
                    yy,xx=np.where(ar>=65);res=grid['resolution'];ox,oy=grid['origin']
                    tree=cKDTree(np.column_stack((ox+(xx+.5)*res,oy+(yy+.5)*res)))
                    trans=tf.lookup_transform('map',latest_scan.header.frame_id,rclpy.time.Time()).transform;q=trans.rotation;theta=2*math.atan2(q.z,q.w)
                    rr=np.array(latest_scan.ranges);angles=latest_scan.angle_min+np.arange(len(rr))*latest_scan.angle_increment+theta
                    good=np.isfinite(rr)&(rr>.3)&(rr<8.)
                    pts=np.column_stack((trans.translation.x+rr[good]*np.cos(angles[good]),trans.translation.y+rr[good]*np.sin(angles[good])))
                    distance=tree.query(pts)[0]
                    result['scan_map_distance_raw_full']={'p50':float(np.percentile(distance,50)),'p95':float(np.percentile(distance,95)),'fraction_within_10cm':float((distance<=.1).mean()),'rays':len(distance)}
                    localization_range=float(meta.get('localization_max_range_m',LOCALIZATION_RANGE))
                    near=rr[good]<=localization_range;nd=distance[near]
                    result['scan_map_distance']={'scope':'configured localization geometry','max_range_m':localization_range,'rays':len(nd),'p50':float(np.percentile(nd,50)) if len(nd) else None,'p95':float(np.percentile(nd,95)) if len(nd) else None,'fraction_within_10cm':float((nd<=.1).mean()) if len(nd) else 0.}
                    result['scan_map_distance_last_scan']=dict(result['scan_map_distance'])
                    if scan_samples:
                        distances=[tree.query(pts[ranges<=localization_range])[0] for stamp,pts,ranges in scan_samples]
                        all_distances=np.concatenate(distances)
                        result['scan_map_distance']={'scope':'entire stationary check; independent live scans projected with acquisition-time TF','max_range_m':localization_range,'rays':len(all_distances),'p50':float(np.percentile(all_distances,50)),'p95':float(np.percentile(all_distances,95)),'fraction_within_10cm':float((all_distances<=.1).mean()),'scan_count':len(distances),'sample_span_seconds':scan_samples[-1][0]-scan_samples[0][0],'minimum_rays_per_scan':min(map(len,distances)),'per_scan_fraction_p10_p50_p90':np.percentile([np.mean(d<=.1) for d in distances],[10,50,90]).tolist()}
                elif current_meta.get('fresh_mapping_origin_confirmed'):
                    result['scan_map_distance']={'scope':'new map is being built; no prior map for scan comparison','deferred_until_map_save':True}
        critical=['/scan_raw','/trace/scan','/odom'];required=[k for k,t in spec]
        result['passed']=bool(poses and result['pose_pp'][0]<=.02 and result['pose_pp'][1]<=.02 and result['pose_pp'][2]<=math.radians(2)
            and all(k in rows for k in required) and all(result['topics'][k]['age_p95']<=.2 and result['topics'][k]['max_gap']<.5 for k in critical)
            and result['topics']['/trace/depth/points']['age_max']<.5 and result['topics']['/trace/depth/points']['max_gap']<.5
            and gates and not any(g['armed'] for g in gates) and not result['duplicates'] and not (ROOT/'data/localization_fault.json').exists())
        if 'amcl' in result['nodes']:
            result['passed']=bool(result['passed'] and map_poses and result['map_pose_pp'][0]<=.02 and result['map_pose_pp'][1]<=.02
                and result['map_pose_pp'][2]<=math.radians(2) and result['scan_map_distance']['fraction_within_10cm']>=.9
                and result['tf_publishers'].get('map->odom')==1 and result['tf_publishers'].get('odom->base_footprint')==1)
        if current_meta.get('fixed_local_map_anchor'):
            result['passed']=bool(result['passed'] and result.get('fixed_local_anchor_checked') and map_poses
                and result['map_pose_pp'][0]<=.02 and result['map_pose_pp'][1]<=.02 and result['map_pose_pp'][2]<=math.radians(2)
                and result.get('scan_map_distance',{}).get('fraction_within_10cm',0)>=.9
                and result.get('scan_map_distance',{}).get('rays',0)>=60
                and result.get('scan_map_distance',{}).get('scan_count',0)>=60
                and result.get('scan_map_distance',{}).get('sample_span_seconds',0)>=seconds-5
                and result.get('scan_map_distance',{}).get('minimum_rays_per_scan',0)>=60
                and result['tf_publishers'].get('odom->base_footprint')==1)
        save(session()/('static_check_'+str(time.time_ns())+'.json'),result);print(json.dumps(result),flush=True)
        meta=json.loads((session()/'manifest.json').read_text())
        if meta.get('robot_runtime'):
            state=remote('cat '+shlex.quote(meta['robot_runtime']+'/robot_health.json')+';')
            (session()/('robot_health_'+str(time.time_ns())+'.json')).write_text(state);print('ROBOT',state)
    finally:n.destroy_node();rclpy.try_shutdown()

def replay(trial,seed=None,max_range=8.,candidate=None,checkpoint=None):
    """Run the actual LineOdometry node against preserved real scans, isolated domain."""
    os.environ['ROS_DOMAIN_ID']='47'
    import numpy as np, rclpy
    from rclpy.parameter import Parameter
    from rclpy.serialization import deserialize_message
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
    from trace_autonomy.line_odometry import LineOdometry
    if candidate:
        namespace={'__name__':'trace_autonomy.isolated_candidate','__package__':'trace_autonomy'}
        exec(compile(pathlib.Path(candidate).read_text(),str(candidate),'exec'),namespace)
        LineOdometry=namespace['LineOdometry']
    trial=pathlib.Path(trial);out=session()/('replay_'+trial.name+('_multiframe_seed' if seed else '')+('_range_'+str(max_range) if max_range!=8. else '')+('_candidate' if candidate else ''));out.mkdir(exist_ok=True)
    os.environ['TRACE_RUNTIME_DIR']=str(out)
    con=sqlite3.connect('file:'+str(trial/'sensors.sqlite3')+'?mode=ro',uri=True)
    scans=[deserialize_message(r[0],LaserScan) for r in con.execute("select cdr from samples where topic='/scan_raw' order by id")]
    transforms={}
    for row in con.execute("select cdr from samples where topic='/tf_static' order by id"):
        for t in deserialize_message(row[0],TFMessage).transforms: transforms[t.child_frame_id]=t
    con.close()
    if not scans or not transforms: raise RuntimeError('replay missing scans or static calibration')
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-p','max_range:='+str(max_range)]+(['-p','seed:='+str(seed)] if seed else [])+(['-p','reference_checkpoint:='+str(checkpoint)] if checkpoint else []))
    node=LineOdometry();pub=node.create_publisher(LaserScan,'/scan_raw',qos_profile_sensor_data)
    clock=node.create_publisher(Clock,'/clock',10);static=StaticTransformBroadcaster(node)
    rows=[];sub=node.create_subscription(Odometry,'/trace/line/odom',lambda m:rows.append({
        'stamp':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,
        'pose':[m.pose.pose.position.x,m.pose.pose.position.y,2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w)]}),qos_profile_sensor_data)
    static.sendTransform(list(transforms.values()))
    co=Clock();co.clock=scans[0].header.stamp;clock.publish(co)
    warm=time.monotonic()+1
    while time.monotonic()<warm:rclpy.spin_once(node,timeout_sec=.01)
    start=time.monotonic()
    try:
        for i,m in enumerate(scans):
            co.clock=m.header.stamp;clock.publish(co)
            # Advance /clock before processing input; acquisition stamps stay unchanged.
            for _ in range(3):rclpy.spin_once(node,timeout_sec=.001)
            pub.publish(m);end=time.monotonic()+.06
            old=node.count+node.rejected
            while time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=.001)
                if node.count+node.rejected>old:break
            rclpy.spin_once(node,timeout_sec=.001)
        for _ in range(10):rclpy.spin_once(node,timeout_sec=.002)
        jumps=[]
        from trace_autonomy.laser_odom_guard import motion_fault
        for a,b in zip(rows,rows[1:]):
            fault=motion_fault([a['stamp']]+a['pose'],[b['stamp']]+b['pose'])
            if fault:jumps.append({'reason':fault,'previous':a,'current':b})
        poses=np.array([r['pose'] for r in rows]);pp=np.ptp(poses,axis=0).tolist() if len(poses) else None
        result={'trial':str(trial),'mode':'actual_node_real_motion_replay_isolated_domain_47',
                'input':len(scans),'accepted':node.count,'rejected':node.rejected,'published':len(rows),
                'last_error':node.last_error,'faults':jumps,'final_pose':node.pose.tolist(),
                'elapsed':time.monotonic()-start,'no_independent_pose_truth':True,'pose_pp':pp,'seed':seed,'max_range':max_range,'candidate':str(candidate) if candidate else None,'keyframes':node.reference_changed}
        save(out/'result.json',result);save(out/'poses.json',rows)
        checkpoint={'pose':node.pose,'stamp':np.array([node.previous[0] if node.previous else 0.]),'reference_count':np.array([len(node.references)])}
        for i,(ref,key) in enumerate(node.references):
            checkpoint['points_'+str(i)]=ref.points;checkpoint['normals_'+str(i)]=ref.normals;checkpoint['key_pose_'+str(i)]=key
        np.savez_compressed(out/'reference_checkpoint.npz',**checkpoint)
        print(json.dumps(result))
    finally:node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('stage');parser.add_argument('--trial');parser.add_argument('--seed');parser.add_argument('--candidate');parser.add_argument('--checkpoint');parser.add_argument('--max-range',type=float,default=8.);parser.add_argument('--seconds',type=float,default=60)
    args=parser.parse_args()
    if args.stage=='prepare':prepare()
    elif args.stage=='resume':prepare_recovery();start()
    elif args.stage=='inventory':inventory()
    elif args.stage=='diagnose_robot':diagnose_robot()
    elif args.stage=='diagnose_depth':diagnose_depth()
    elif args.stage=='diagnose_robot_depth':diagnose_depth(True)
    elif args.stage=='capture':capture()
    elif args.stage=='configure_goal':configure_goal()
    elif args.stage=='replay':replay(args.trial,args.seed,args.max_range,args.candidate,args.checkpoint)
    elif args.stage=='start':start()
    elif args.stage=='stop':stop()
    elif args.stage=='disarm':service_stop()
    elif args.stage=='check':check(args.seconds)
    elif args.stage=='record':record(args.seconds)
    elif args.stage=='map':mapping()
    elif args.stage=='localize':localize()
    elif args.stage=='freeze':freeze()
    else:raise ValueError(args.stage)
