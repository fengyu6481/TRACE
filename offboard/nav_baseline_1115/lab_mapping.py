"""Supervised 3 x 4 m laboratory mapping. Startup never arms the chassis."""
import argparse
import hashlib
import json
import math
import pathlib
import signal
import subprocess
import time
import uuid
import baseline as b
import mapping_session as mapping
from region_geometry import polygon, segment_safe, motion_safe

# 2026-12-07: observation-point pedestals P1 (site 1.00,3.00) and P2 (site 2.50,2.00)
# sit on the 2026-11-19 rectangle, and the velocity gate stops inside a 0.44 m
# circumscribed zone. Route inset so every leg keeps >=0.50 m from both pedestals.
ROUTE = [(3.18, 0.), (3.18, -1.38), (0., -1.38), (0., 0.)]

def laboratory_region(sid):
    return dict(confirmed=True, frame='odom', xmin=-.40, xmax=3.60,
        ymin=-2.60, ymax=.40, allowed_polygon=[[-.4,-2.6],[3.6,-2.6],[3.6,.4],[-.4,.4]],
        robot_radius=.30, session_id=sid, region_version=sid, clip_export=False,
        source='2026-11-19 user confirmed 3m wide x 4m long laboratory floor; chassis reference 0.40m from left/bottom, facing diagram up; onsite supervision',
        known_initial_footprint=dict(x=0.,y=0.,radius=.30,basis='user confirmed stationary initial chassis'),
        axes=dict(x='diagram up / initial forward',y='diagram left / initial left'),
        boundary_is_user_estimate=True, boundary_is_physical_wall=False)

def prepare(max_range=8.):
    sid=uuid.uuid4().hex; out=b.BASE/(time.strftime('%Y%m%d_%H%M%S')+'_laboratory_mapping')
    region=laboratory_region(sid);polygon(region)
    if not all(segment_safe(region,a,c) for a,c in zip([(0.,0.)]+ROUTE,ROUTE)):
        raise RuntimeError('invalid laboratory route')
    out.mkdir(); previous=str(b.session())
    b.save(out/'region.json',region)
    b.save(out/'manifest.json',dict(session_id=sid,phase='laboratory_mapping',site='final_laboratory_3x4m',
        started_at=time.time(),previous_session=previous,physical_A_binding_valid=False,
        fresh_mapping_origin_confirmed=True,mapping_region=region,motion_arm_attempted=False,
        movement_started=False,route_completed=False,boundary_binding_verified=True,
        boundary_binding_basis='user-confirmed nominal placement; not independent metric calibration',
        speed_limits=dict(linear=.06,angular=.10,probe_linear=.03),
        localization_max_range_m=max_range,odometry_max_range_m=6.,observation_points_deferred=True,route=ROUTE,
        supervised_motion_budget_seconds=600,independent_metric_calibration=False,
        tool_hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (pathlib.Path(__file__),pathlib.Path(mapping.__file__),pathlib.Path(b.__file__))}))
    subprocess.run(['tar','-czf',str(out/'computer_source_before.tgz'),'-C',str(b.ROOT),
        'trace_autonomy','robot_adapter/bringup_validation','autonomy_region.json'],check=True)
    b.remote('mkdir -p src/trace/backups/laboratory_mapping; tar -czf src/trace/backups/laboratory_mapping/'+sid+'.tgz -C src/trace trace_autonomy autonomy_region.json;')
    (b.BASE/'active_session.txt').write_text(str(out))
    takeover=subprocess.run(b.SSH+['sudo -n systemctl stop start_app_node.service'],capture_output=True,text=True,timeout=35)
    b.save(out/'factory_takeover.json',dict(returncode=takeover.returncode,stdout=takeover.stdout,stderr=takeover.stderr))
    if takeover.returncode:raise RuntimeError('factory takeover failed')
    b.require_exclusive_hardware()
    print('LAB_SESSION',out,flush=True)

def check():
    b.LOCALIZATION_RANGE=float(json.loads((b.session()/'manifest.json').read_text()).get('localization_max_range_m',8.));b.check(60)
    p=max(b.session().glob('static_check_*.json'),key=lambda p:p.stat().st_mtime)
    result=json.loads(p.read_text());meta=json.loads((b.session()/'manifest.json').read_text())
    meta.update(static_check_passed=bool(result['passed']),static_check_file=str(p))
    b.save(b.session()/'manifest.json',meta)
    if not result['passed']:raise RuntimeError('stationary check failed; remains disarmed')

def snapshot():
    import numpy as np
    import cv2
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan,CompressedImage
    from tf2_ros import Buffer,TransformListener
    rclpy.init();n=rclpy.create_node('laboratory_snapshot',parameter_overrides=[Parameter('use_sim_time',value=True)])
    tf=Buffer();listener=TransformListener(tf,n);latest={}
    subs=[n.create_subscription(LaserScan,'/scan_raw',lambda m:latest.update(scan=m),qos_profile_sensor_data),
        n.create_subscription(CompressedImage,'/trace/capture/rgb/compressed',lambda m:latest.update(rgb=m),qos_profile_sensor_data)]
    try:
        end=time.monotonic()+5
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
        m=latest['scan'];t=tf.lookup_transform('odom',m.header.frame_id,rclpy.time.Time()).transform
        yaw=2*math.atan2(t.rotation.z,t.rotation.w);rr=np.asarray(m.ranges);aa=m.angle_min+np.arange(len(rr))*m.angle_increment+yaw
        good=np.isfinite(rr)&(rr>=m.range_min)&(rr<=min(m.range_max,8.))
        points=np.column_stack((t.translation.x+rr[good]*np.cos(aa[good]),t.translation.y+rr[good]*np.sin(aa[good])))
        out=b.session()/('snapshot_'+time.strftime('%H%M%S'));out.mkdir()
        if 'rgb' in latest:(out/'camera.jpg').write_bytes(bytes(latest['rgb'].data))
        b.save(out/'scan_odom.json',dict(stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,points=points.tolist()))
        im=np.full((1000,900,3),245,np.uint8)
        def pixel(x,y):return round((2.-y)*110),round((5.-x)*110)
        for v in np.arange(-3,8,.5):
            cv2.line(im,pixel(v,-5),pixel(v,3),(225,225,225),1)
            cv2.line(im,pixel(-3,v),pixel(8,v),(225,225,225),1)
        for x,y in points:cv2.circle(im,pixel(x,y),2,(20,20,20),-1)
        region=json.loads((b.session()/'region.json').read_text());poly=region['allowed_polygon']
        cv2.polylines(im,[np.array([pixel(*p) for p in poly])],True,(210,140,0),2)
        cv2.polylines(im,[np.array([pixel(*p) for p in [(0.,0.)]+ROUTE])],False,(0,170,0),2)
        cv2.circle(im,pixel(0,0),33,(0,0,255),2)
        cv2.arrowedLine(im,pixel(0,0),pixel(.5,0),(0,0,255),2)
        cv2.putText(im,'Lab: up=+x, left=+y; blue=allowed, green=route',(15,25),0,.5,(0,0,0),1)
        cv2.imwrite(str(out/'scan.png'),im)
        route_points=[(0.,0.)]+ROUTE
        clearance=min((min(math.hypot(x-a[0],y-a[1]) for a in route_points) for x,y in points),default=0.)
        b.save(out/'review.json',dict(valid_rays=len(points),route_vertices_min_return_distance=clearance,
            boundary_is_user_estimate=True,independent_metric_calibration=False))
        print('LAB_SNAPSHOT',out,flush=True)
    finally:n.destroy_node();rclpy.try_shutdown()

def drive(route):
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    from std_srvs.srv import SetBool,Trigger
    out=b.session();meta=json.loads((out/'manifest.json').read_text());region=json.loads((out/'region.json').read_text())
    if meta.get('phase')!='laboratory_mapping':raise RuntimeError('wrong session')
    if not meta.get('static_check_passed'):raise RuntimeError('static check required')
    if route in ('lab_rectangle','lab_recovery') and not meta.get('probe_independently_accepted'):raise RuntimeError('onsite probe confirmation required')
    if route=='probe' and meta.get('motion_arm_attempted'):raise RuntimeError('probe requires untouched initial session')
    rclpy.init();n=rclpy.create_node('laboratory_supervised_route',parameter_overrides=[Parameter('use_sim_time',value=True)])
    tf_state=dict(pose=None,odom_at=0.,depth_stamp=0.,gate={},gate_at=0.,requested=None,requested_at=0.)
    s=tf_state;history=[];events=[];success=False;reason=None;initial=None;movement=False;stopped=False
    pub=n.create_publisher(Twist,'/trace/cmd_requested',1);arm=n.create_client(SetBool,'/trace/arm');stop=n.create_client(Trigger,'/trace/stop')
    def interrupted(signum,frame):raise KeyboardInterrupt('signal '+str(signum))
    signal.signal(signal.SIGTERM,interrupted)
    signal.signal(signal.SIGINT,interrupted)
    def odom(m):
        p=m.pose.pose.position;q=m.pose.pose.orientation;s.update(pose=[p.x,p.y,2*math.atan2(q.z,q.w)],odom_at=time.monotonic())
    def gate(m):s.update(gate=json.loads(m.data),gate_at=time.monotonic())
    def requested(m):s.update(requested=[m.linear.x,m.angular.z],requested_at=time.monotonic())
    subs=[n.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data),
        n.create_subscription(PointCloud2,'/trace/depth/points',lambda m:s.update(depth_stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9),QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE)),
        n.create_subscription(String,'/trace/gate_state',gate,qos_profile_sensor_data),
        n.create_subscription(Twist,'/trace/cmd_requested',requested,qos_profile_sensor_data)]
    def command(v=0.,w=0.):
        m=Twist();m.linear.x=v;m.angular.z=w;pub.publish(m)
    def pump(sec):
        until=time.monotonic()+sec
        while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.01)
    def call(client,req):
        if not client.wait_for_service(timeout_sec=2):raise RuntimeError('missing service '+client.srv_name)
        f=client.call_async(req);until=time.monotonic()+3
        while not f.done() and time.monotonic()<until:command();pump(.02)
        if not f.done() or f.result() is None or not f.result().success:raise RuntimeError('service rejected '+str(f.result() if f.done() else 'timeout'))
        return f.result()
    def fresh(require_command=True):
        age=n.get_clock().now().nanoseconds*1e-9-s['depth_stamp']
        if not s['pose'] or time.monotonic()-s['odom_at']>3.0:raise RuntimeError('odometry_stale')
        if not 0<=age<3.0:raise RuntimeError('depth_stale')
        if time.monotonic()-s['gate_at']>1.5:raise RuntimeError('gate_state_stale')
        if require_command and time.monotonic()-s['requested_at']>.4:raise RuntimeError('collision_monitor_stale')
        if (b.ROOT/'data/localization_fault.json').exists():raise RuntimeError('localization_fault_latched')
        if not motion_safe(region,*s['pose'],0.,0.):raise RuntimeError('region_boundary')
    def wrap(a):return math.atan2(math.sin(a),math.cos(a))
    def prepare_arm():
        until=time.monotonic()+10
        while time.monotonic()<until:
            if s['gate'].get('armed'):raise RuntimeError('must_start_disarmed')
            command(.02,0.);pump(.05)
            if s['pose'] and s['depth_stamp'] and s['gate'] and time.monotonic()-s['gate_at']<1.5 and s['requested'] and s['requested'][0]>.001:break
        fresh()
        if not s['requested'] or s['requested'][0]<=.001:raise RuntimeError('collision monitor blocks initial request')
    try:
        check_result=json.loads(pathlib.Path(meta['static_check_file']).read_text())
        recorder=json.loads((out/'recorder.process.json').read_text())
        process=pathlib.Path('/proc/'+str(recorder['pid']))
        if not process.exists() or 'record_offboard_trial' not in (process/'cmdline').read_bytes().decode(errors='replace'):raise RuntimeError('raw recorder missing')
        if time.time()-recorder['started']>570:raise RuntimeError('raw recording window nearly exhausted')
        if (route=='probe' and time.time()-check_result['finished_at']>180) or check_result['seconds']<59:raise RuntimeError('recent 60s static pass required')
        if route in ('lab_rectangle','lab_recovery') and time.time()-check_result['finished_at']>180:raise RuntimeError('recent stationary confirmation required')
        if route=='lab_recovery':
            if not meta.get('recovery_authorized_by_user'):raise RuntimeError('explicit recovery authorization required')
            interrupted_result=meta.get('interrupted_route_result',{})
            if not interrupted_result.get('stop_acknowledged') or 'odometry_not_ready' not in interrupted_result.get('reason',''):raise RuntimeError('unqualified recovery reason')
            if check_result.get('scan_map_distance',{}).get('fraction_within_10cm',0)<.9:raise RuntimeError('recovery scan/map agreement insufficient')
        prepare_arm()
        initial=s['pose'].copy()
        if route=='probe' and (math.hypot(*initial[:2])>.025 or abs(initial[2])>.04):raise RuntimeError('initial placement moved')
        targets=[(.20,0.)] if route=='probe' else ROUTE[2:] if route=='lab_recovery' else ROUTE
        if route=='lab_recovery':
            saved=meta['interrupted_route_result']['final_pose']
            if math.hypot(initial[0]-saved[0],initial[1]-saved[1])>.03 or abs(wrap(initial[2]-saved[2]))>.05:raise RuntimeError('recovery pose changed')
        if not all(segment_safe(region,a,c) for a,c in zip([initial[:2]]+targets,targets)):raise RuntimeError('route outside region')
        meta['motion_arm_attempted']=True
        meta.setdefault('first_motion_started_at',time.time());b.save(out/'manifest.json',meta)
        if route=='lab_recovery':
            meta['recovery_started_at']=time.time();meta['recovery_budget_seconds']=180
            meta['recovery_authorization']='user explicitly requested remaining supervised return after fault and stationary requalification'
            b.save(out/'manifest.json',meta)
        budget_start=meta['recovery_started_at'] if route=='lab_recovery' else meta['first_motion_started_at']
        budget_seconds=180 if route=='lab_recovery' else 600
        if time.time()-budget_start>=budget_seconds:raise RuntimeError('session motion budget exhausted')
        call(arm,SetBool.Request(data=True));started=time.monotonic();armed_at=started;index=0;last_pose=initial;last_progress=started;last_report=0.
        print('LAB_MOVING',route,initial,flush=True)
        while time.monotonic()-started<(25 if route=='probe' else 600):
            fresh();x,y,a=s['pose']
            if time.time()-budget_start>=budget_seconds:raise RuntimeError('session motion budget exhausted')
            if time.monotonic()-armed_at>1.5 and not s['gate'].get('armed'):raise RuntimeError('gate disarmed '+str(s['gate']))
            if time.time()-recorder['started']>590 or not process.exists() or (process/'stat').read_text().split()[2]=='Z':raise RuntimeError('raw recorder ended')
            movement=movement or math.hypot(x-initial[0],y-initial[1])>.025 or abs(wrap(a-initial[2]))>.04
            if index==len(targets):
                error=wrap(-a)
                if route=='probe' or abs(error)<.07:success=True;break
                v=0.;w=max(-.10,min(.10,.9*error))
            else:
                tx,ty=targets[index];d=math.hypot(tx-x,ty-y)
                if d<(.012 if route=='probe' else .06):
                    command();events.append(dict(waypoint=index,pose=s['pose'].copy(),stamp=time.time()));index+=1
                    print('LAB_WAYPOINT',index,s['pose'],flush=True)
                    if route=='probe':success=True;break
                    call(stop,Trigger.Request())
                    settle_end=time.monotonic()+2
                    while time.monotonic()<settle_end:
                        command();pump(.04);fresh(require_command=False)
                    prepare_arm();call(arm,SetBool.Request(data=True));armed_at=time.monotonic()
                    last_progress=time.monotonic();last_pose=s['pose'].copy();continue
                error=wrap(math.atan2(ty-y,tx-x)-a);w=max(-.10,min(.10,.9*error))
                v=min(.03 if route=='probe' else .06,max(.015,.4*d)) if abs(error)<.15 else 0.
                if route=='probe':v=min(.03,max(.015,.4*max(0.,tx-x)));w=max(-.05,min(.05,-.9*a))
                if route=='probe' and (abs(y)>.05 or abs(a)>.12):raise RuntimeError('probe lateral or heading drift')
            if not motion_safe(region,x,y,a,v,w):raise RuntimeError('predicted boundary crossing')
            command(v,w);pump(.04)
            if math.hypot(x-last_pose[0],y-last_pose[1])>.015 or abs(wrap(a-last_pose[2]))>.03:last_progress=time.monotonic();last_pose=s['pose'].copy()
            if time.monotonic()-last_progress>7:raise RuntimeError('blocked_no_progress')
            if time.monotonic()-last_report>1:
                row=dict(stamp=time.time(),pose=s['pose'].copy(),waypoint=index,gate=s['gate']);history.append(row)
                b.save(out/'mapping_motion_live.json',row);last_report=time.monotonic()
        if not success:raise RuntimeError('route_timeout')
    except (Exception,KeyboardInterrupt) as e:
        reason=str(e) or type(e).__name__;events.append(dict(error=reason,stamp=time.time()));print('LAB_STOP_REASON',reason,flush=True)
    finally:
        command()
        try:r=call(stop,Trigger.Request());stopped=True;events.append(dict(stop=r.message,success=r.success))
        except Exception as e:events.append(dict(stop_error=str(e)))
        for _ in range(8):command();pump(.05)
        result=dict(route=route,success=success and stopped,reason=reason,history=history,events=events,
            initial_pose=initial,final_pose=s['pose'],movement_observed=movement,stop_acknowledged=stopped,finished_at=time.time())
        b.save(out/('motion_'+time.strftime('%H%M%S')+'_'+route+'.json'),result)
        current=json.loads((out/'manifest.json').read_text());current['movement_started']=bool(current.get('movement_started') or movement)
        if route=='probe':current['probe_result']=result
        elif route=='lab_recovery':current.update(coverage_route_completed=result['success'],recovery_result=result,
            mapping_status='mobile_route_completed_with_recovery' if result['success'] else 'recovery_interrupted')
        else:
            current.update(route_completed=result['success'],coverage_route_completed=result['success'],mapping_status='mobile_route_complete' if result['success'] else 'mobile_route_interrupted')
            if not result['success']:current['interrupted_route_result']=result
        b.save(out/'manifest.json',current)
        n.destroy_node();rclpy.try_shutdown();print('LAB_MOTION_FINISHED',json.dumps({k:v for k,v in result.items() if k!='history'}),flush=True)
    if not success or not stopped:raise RuntimeError(reason or 'stop unacknowledged')

def accept_probe(distance):
    meta=json.loads((b.session()/'manifest.json').read_text())
    result=meta.get('probe_result',{})
    reached=any('waypoint' in event for event in result.get('events',[]))
    # Preserve a failed attempt as failed. Independent onsite evidence may
    # qualify continuation only after this identified zero-output idle case.
    qualified=bool(result.get('success') or (reached and result.get('movement_observed')
        and result.get('stop_acknowledged') and result.get('reason')=='collision_monitor_stale'))
    if not qualified:raise RuntimeError('completed short displacement and acknowledged stop required')
    if not .15<=distance<=.25:raise RuntimeError('probe displacement inconsistent; inspect before continuing')
    meta.update(probe_independently_accepted=True,probe_onsite_distance_m=distance,
        probe_continuation_basis='onsite physical check after reached waypoint and disarm; original attempt result preserved',
        probe_confirmation_source='onsite user confirms direction, approximate displacement, and stopped state',
        probe_distance_precision='approximate onsite confirmation; not independent metric calibration')
    b.save(b.session()/'manifest.json',meta);print('PROBE_ACCEPTED',distance)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('stage',choices=['prepare','start','check','snapshot','probe','accept_probe','drive','resume','save','stop'])
    parser.add_argument('--distance',type=float);parser.add_argument('--max-range',type=float,choices=[4.,8.],default=8.);args=parser.parse_args()
    if args.stage=='prepare':prepare(args.max_range)
    elif args.stage=='start':mapping.start()
    elif args.stage=='check':check()
    elif args.stage=='snapshot':snapshot()
    elif args.stage=='probe':drive('probe')
    elif args.stage=='accept_probe':accept_probe(args.distance)
    elif args.stage=='drive':drive('lab_rectangle')
    elif args.stage=='resume':drive('lab_recovery')
    elif args.stage=='save':mapping.save_map()
    elif args.stage=='stop':b.service_stop();b.end_group('collision_lifecycle');b.end_group('collision_monitor');b.stop()
