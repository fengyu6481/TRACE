"""One recorded Nav2 goal, bounded in time and space, always cancels and disarms."""
import argparse,json,math,os,pathlib,time,sys,statistics
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from nav_msgs.msg import Odometry,OccupancyGrid
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from nav2_msgs.action import NavigateToPose, Spin
from tf2_ros import Buffer,TransformListener
import baseline

p=argparse.ArgumentParser();p.add_argument('--target',nargs=3,type=float);p.add_argument('--distance',type=float,default=.3)
p.add_argument('--turn',type=float,default=0);p.add_argument('--timeout',type=float,default=120)
p.add_argument('--envelope',type=float,default=.6);p.add_argument('--label',required=True)
p.add_argument('--position-tolerance',type=float,default=.15);p.add_argument('--yaw-tolerance-deg',type=float,default=10.)
p.add_argument('--cancel-after',type=float);p.add_argument('--local-scan-anchor',action='store_true')
p.add_argument('--cancel-file',type=pathlib.Path);p.add_argument('--expected-session');p.add_argument('--expected-map')
p.add_argument('--behavior-tree', type=pathlib.Path, help='Nav2 behavior tree for this goal')
p.add_argument('--station-heading', action='store_true',
               help='finish the station position before aligning its heading')
a=p.parse_args()
if a.station_heading and (a.target is None or a.behavior_tree is not None):
    p.error('--station-heading requires --target and uses the station behavior tree')
if a.behavior_tree:
    a.behavior_tree = a.behavior_tree.resolve(strict=True)
    if not a.behavior_tree.is_file():
        p.error('--behavior-tree must be an XML file')
if not 0<a.timeout<=120 or not 0<a.envelope<=4:raise ValueError('invalid limits')
if not .01<=a.position_tolerance<=.30 or not 1<=a.yaw_tolerance_deg<=20:raise ValueError('invalid arrival acceptance')
session_dir=baseline.session()
parent_pid=os.getppid()
def check_request():
    if a.cancel_file and (a.cancel_file.exists() or os.getppid()!=parent_pid):
        raise InterruptedError('dashboard_cancelled')
    if a.expected_session or a.expected_map:
        if baseline.session()!=session_dir:raise RuntimeError('active_session_changed')
        current=json.loads((session_dir/'manifest.json').read_text())
        if (current.get('session_id'),current.get('map_id'))!=(a.expected_session,a.expected_map):
            raise RuntimeError('dashboard_epoch_changed')
check_request()
meta=json.loads((session_dir/'manifest.json').read_text())
current_epoch_map=(a.local_scan_anchor and meta.get('current_epoch_navigation_map',{}).get('map_id')==meta.get('map_id')
    and meta.get('current_session_site_map_binding') is True and meta.get('fixed_local_map_anchor') is not None)
if meta.get('old_map_localization_qualified') is False and not current_epoch_map:
    raise RuntimeError('saved map localization is unqualified; a user-anchored site pose is display-only until map correspondence is verified')
if meta.get('fixed_local_map_anchor') and not a.local_scan_anchor:raise RuntimeError('session uses local scan anchor; explicit mode required')
if a.local_scan_anchor and not meta.get('fixed_local_map_anchor'):raise RuntimeError('no measured local scan anchor registered')
start_record_path=baseline.session()/'project_start_pose.json'
start_record=json.loads(start_record_path.read_text()) if start_record_path.exists() else {}
registered_start=(meta.get('project_start_pose_binding_valid') is True
    and meta.get('project_start_pose_map_id')==meta.get('map_id')
    and start_record.get('id')=='PROJECT_START'
    and start_record.get('map_id')==meta.get('map_id'))
if meta.get('physical_A_binding_valid') is not True and not meta.get('recovery_mode') and not registered_start and not current_epoch_map:
    raise RuntimeError('physical A binding not valid; refuse motion')
out=session_dir/('goal_'+time.strftime('%H%M%S')+'_'+a.label);out.mkdir()
baseline.record(min(150,a.timeout+25));time.sleep(1)
rclpy.init();n=rclpy.create_node('baseline_single_goal',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer(node=n);tl=TransformListener(tf,n);poses=[];gates=[];commands=[];navcommands=[];odom_at=0.;h=None
def odom(m):
    global odom_at
    odom_at=time.monotonic();p=m.pose.pose.position;q=m.pose.pose.orientation
    poses.append([time.time(),p.x,p.y,2*math.atan2(q.z,q.w)])
subs=[n.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data),
      n.create_subscription(String,'/trace/gate_state',lambda m:gates.append(json.loads(m.data)),qos_profile_sensor_data),
      n.create_subscription(Twist,'/trace/cmd_requested',lambda m:commands.append([time.monotonic(),m.linear.x,m.angular.z]),qos_profile_sensor_data),
      n.create_subscription(Twist,'/trace/nav_cmd',lambda m:navcommands.append([time.monotonic(),m.linear.x,m.angular.z]),qos_profile_sensor_data)]
arm=n.create_client(SetBool,'/trace/arm');stop=n.create_client(Trigger,'/trace/stop')
maps=[]
map_sub=n.create_subscription(OccupancyGrid,'/trace/bounded_map',maps.append,
    QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
# Explicit action name prevents accidental binding to another task server.
nav=ActionClient(n,NavigateToPose,'/navigate_to_pose')
def pump(sec):
    end=time.monotonic()+sec
    while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
def future(f,sec=5):
    end=time.monotonic()+sec
    while not f.done() and time.monotonic()<end:pump(.02)
    if not f.done():raise RuntimeError('bounded_future_timeout')
    return f.result()
def call(c,req):
    if not c.wait_for_service(timeout_sec=3):raise RuntimeError('service_missing')
    return future(c.call_async(req))
def pose(startup=False):
    # A fresh buffer must span AMCL's future-dated map->odom and current odom.
    # This allowance is startup only; freshness checks still apply before arm.
    limit=3. if startup else 1.
    end=time.monotonic()+limit;last=None
    while time.monotonic()<end:
        try:
            t=tf.lookup_transform('map','base_footprint',rclpy.time.Time());q=t.transform.rotation;p=t.transform.translation
            return [p.x,p.y,2*math.atan2(q.z,q.w)]
        except Exception as e:last=e;pump(.02)
    raise RuntimeError('TF_not_ready_within_'+str(limit)+'s:'+str(last))
# Failures that mean the link/gate dropped, not that the pose was unreachable.
# The mission retries these at the same station; everything else is a real result.
LINK_FAILURES={'odometry_stale','odometry_not_fresh_preflight','localization_fault_latched'}
GATE_FAILURES={'spatial_envelope'}
result={'label':a.label,'requested_at':time.time(),'timeout':a.timeout,'envelope':a.envelope,
        'acceptance_position_m':a.position_tolerance,'acceptance_yaw_deg':a.yaw_tolerance_deg,
        'independent_position_error':None,'independent_yaw_error':None,'passed':False}
result['localization_mode']='session_only_measured_scan_anchor_plus_checked_odometry' if a.local_scan_anchor else 'AMCL'
if a.behavior_tree:
    result['behavior_tree'] = str(a.behavior_tree)
meta=json.loads((baseline.session()/'manifest.json').read_text())
result.update({k:meta.get(k) for k in ('session_id','map_id','region_version','frozen_version')})


def execute_action(client, goal, phase, origin, deadline):
    global h
    result['active_phase'] = phase
    if not client.wait_for_server(timeout_sec=5):
        raise RuntimeError(f'Nav2_{phase}_unavailable')
    check_request()
    h=future(client.send_goal_async(goal));result['accepted']=h.accepted
    if not h.accepted:raise RuntimeError('goal_rejected')
    f=h.get_result_async();accepted=time.monotonic();result.setdefault('accepted_at', time.time())
    # Wait for this goal's collision-checked command while chassis remains disarmed.
    end=min(time.monotonic()+10, deadline)
    while time.monotonic()<end:
        check_request()
        pump(.04)
        if f.done():break
        if commands and commands[-1][0]>accepted and time.monotonic()-commands[-1][0]<.2 and (abs(commands[-1][1])>.001 or abs(commands[-1][2])>.001):break
    else:raise RuntimeError('no_fresh_collision_checked_command_in_10s')
    if f.done():
        if f.result().status!=4:raise RuntimeError('goal_finished_before_arm:'+str(f.result().status))
        result['completed_without_arm']=True
    if not f.done():
        # Persist before sending: an interrupted arm transaction must not allow start()
        # to silently call a possibly moved chassis physical A.
        check_request()
        meta=json.loads((session_dir/'manifest.json').read_text())
        meta['motion_arm_attempted']=True;meta['last_motion_arm_attempt']=time.time()
        baseline.save(session_dir/'manifest.json',meta)
        # Right after a localisation/navigation restart the guard still sees a stale odometry
        # estimate and refuses to arm. The chassis is disarmed and uncommanded, so waiting and
        # asking again is the whole fix; the alternative wasted a whole station attempt on a
        # condition that clears in under two seconds.
        settle=time.monotonic()+8
        while time.monotonic()-odom_at>1.0 and time.monotonic()<settle:pump(.1)
        for attempt in range(1,5):
            check_request()
            r=call(arm,SetBool.Request(data=True));result['arm']={'success':r.success,'message':r.message}
            if r.success:break
            pump(1.)
        if not r.success:raise RuntimeError('arm_rejected:'+r.message)
        armed_at=time.monotonic();armed_robot=n.get_clock().now().nanoseconds*1e-9
        print('MOVING',a.label,phase,'target',target,flush=True)
        while not f.done() and time.monotonic()<deadline:
            check_request()
            pump(.04);current=pose()
            # Motion is already prevented upstream: the readiness gate zeroes commands on a
            # stale scan or pose. Watching odometry here is a report, not the first line of
            # defence, so it must tolerate the 0.5-2 s Wi-Fi hiccups this link produces
            # instead of turning each one into a dead leg.
            if time.monotonic()-odom_at>2.0:raise RuntimeError('odometry_stale')
            if math.hypot(current[0]-origin[0],current[1]-origin[1])>a.envelope:raise RuntimeError('spatial_envelope')
            if (baseline.ROOT/'data/localization_fault.json').exists():raise RuntimeError('localization_fault_latched')
            if gates and gates[-1].get('stamp',0)>armed_robot and not gates[-1]['armed']:
                reason=gates[-1]['reason']
                recoveries=result.setdefault('gate_recoveries',[])
                if reason not in ('disarmed','odometry_not_ready','pose_stale','scan_stale') or len(recoveries)>=12:
                    raise RuntimeError('gate_disarmed:'+reason)
                # The vehicle is already stopped. Continue this same Nav2 action once
                # fresh commands/odometry return; arm() validates vehicle-side inputs.
                recovery_end=min(time.monotonic()+8,deadline)
                while time.monotonic()<recovery_end:
                    check_request();pump(.1)
                    if (time.monotonic()-odom_at<.3 and commands
                            and time.monotonic()-commands[-1][0]<.2):
                        r=call(arm,SetBool.Request(data=True))
                        if r.success:
                            recoveries.append(dict(at=time.time(),reason=reason))
                            armed_robot=n.get_clock().now().nanoseconds*1e-9
                            pump(.15)
                            break
                else:
                    raise RuntimeError('gate_recovery_timeout:'+reason)
            if a.cancel_after and time.monotonic()-armed_at>=a.cancel_after:
                result['expected_cancel']=True;break
        if not f.done() and not result.get('expected_cancel'):raise RuntimeError('goal_timeout')
    return f.result().status if f.done() else None


def pose_goal(target, tree):
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = n.get_clock().now().to_msg()
    if tree:
        goal.behavior_tree = str(tree)
    goal.pose.pose.position.x, goal.pose.pose.position.y = target[:2]
    goal.pose.pose.orientation.z = math.sin(target[2] / 2)
    goal.pose.pose.orientation.w = math.cos(target[2] / 2)
    return goal


try:
    # Discovery may lag a freshly created subscriber. Wait for fresh evidence while disarmed.
    end=time.monotonic()+8
    while time.monotonic()<end:
        check_request()
        pump(.04)
        if odom_at and time.monotonic()-odom_at<1.2 and gates and maps:break
    origin=pose(startup=True);result['origin']=origin
    if time.monotonic()-odom_at>1.2:raise RuntimeError('odometry_not_fresh_preflight')
    if not gates or gates[-1]['armed']:raise RuntimeError('must_start_disarmed')
    if not maps or maps[-1].header.frame_id!='map' or not maps[-1].info.width or not maps[-1].info.height:
        raise RuntimeError('current bounded map unavailable')
    target=a.target or [origin[0]+a.distance*math.cos(origin[2]),origin[1]+a.distance*math.sin(origin[2]),origin[2]+math.radians(a.turn)]
    result['target']=target
    started = time.monotonic()
    deadline = started + a.timeout
    if a.station_heading:
        tree = baseline.TOOLS / 'navigation_station_position.xml'
        status = 4
        if math.dist(origin[:2], target[:2]) > min(.14, a.position_tolerance):
            status = execute_action(nav, pose_goal(target, tree), 'position', origin, deadline)
            result['position_status'] = status
            if status == 4:
                stopped = call(stop, Trigger.Request())
                if not stopped.success:
                    raise RuntimeError('station_position_stop_failed:' + stopped.message)
                pump(1.5)
        if status == 4:
            current = pose()
            if math.dist(current[:2], target[:2]) > a.position_tolerance:
                raise RuntimeError('station_position_outside_acceptance')
            angle = math.remainder(target[2] - current[2], math.tau)
            result['heading_requested_rad'] = angle
            if abs(angle) > min(math.radians(12), math.radians(a.yaw_tolerance_deg)):
                remaining = int(deadline - time.monotonic())
                if remaining < 1:
                    raise RuntimeError('goal_timeout')
                goal = Spin.Goal(target_yaw=angle, time_allowance=Duration(sec=remaining))
                spin = ActionClient(n, Spin, '/spin')
                status = execute_action(spin, goal, 'heading', origin, deadline)
                result['heading_status'] = status
        result['action_status'] = status
    else:
        result['action_status'] = execute_action(
            nav, pose_goal(target, a.behavior_tree), 'navigation', origin, deadline)
    check_request()
    result['final_pose']=pose();result['elapsed_from_accept']=time.monotonic()-started
    result['position_error']=math.hypot(result['final_pose'][0]-target[0],result['final_pose'][1]-target[1])
    result['yaw_error']=abs(math.atan2(math.sin(result['final_pose'][2]-target[2]),math.cos(result['final_pose'][2]-target[2])))
    result['estimated_motion']=math.hypot(result['final_pose'][0]-origin[0],result['final_pose'][1]-origin[1])
    result['passed']=result['action_status']==4 and result['position_error']<=a.position_tolerance and result['yaw_error']<=math.radians(a.yaw_tolerance_deg)
    if a.label.startswith('short') and result['estimated_motion']<.15:result['passed']=False;result['error']='insufficient_short_motion'
except Exception as e:
    result['error']=str(e)
    head=str(e).split(':')[0]
    result['failure_kind']=('link' if head in LINK_FAILURES or head.startswith('TF_not_ready') else
                            'gate' if head in GATE_FAILURES or head.startswith('gate_disarmed') else
                            'motion')
finally:
    if a.cancel_file and (a.cancel_file.exists() or os.getppid()!=parent_pid):
        try:call(stop,Trigger.Request())
        except Exception:pass
    if h and h.accepted:
        try:
            cancel=future(h.cancel_goal_async(),3);result['cancel_return_code']=cancel.return_code
        except Exception as e:result['cancel_error']=str(e)
    try:
        s=call(stop,Trigger.Request());result['stop']={'success':s.success,'message':s.message}
    except Exception as e:result['stop_error']=str(e)
    pump(1.5)
    if result.get('action_status')==4:
        settled=[]
        try:
            for _ in range(30):pump(.05);settled.append(pose())
            sp=[statistics.median(p[i] for p in settled) for i in (0,1)]
            sp.append(math.atan2(sum(math.sin(p[2]) for p in settled),sum(math.cos(p[2]) for p in settled)))
            result['settled_pose']=sp;result['settled_position_error']=math.hypot(sp[0]-target[0],sp[1]-target[1]);result['settled_yaw_error']=abs(math.atan2(math.sin(sp[2]-target[2]),math.cos(sp[2]-target[2])))
            if result['settled_position_error']>a.position_tolerance or result['settled_yaw_error']>math.radians(a.yaw_tolerance_deg):
                result['passed']=False;result['error']='settled_pose_outside_acceptance'
        except Exception as e:result['passed']=False;result['settled_pose_error']=str(e)
    result.update(poses=poses,commands=commands,navcommands=navcommands,gates=gates)
    result['finished_at']=time.time()
    meta=json.loads((session_dir/'manifest.json').read_text())
    try:
        state=baseline.remote('cat '+meta['robot_runtime']+'/robot_health.json;')
        (out/'robot_health_after.json').write_text(state)
        hs=json.loads(state);last=hs['last'];mot=last['/ros_robot_controller/set_motor'];gate=last['/trace/gate_state'];driver=last['/trace/driver_cmd']
        result['parked_zero_motors_verified']=bool(abs(time.time()-hs['stamp'])<4 and not gate['armed'] and len(mot['motor_rps'])==4 and all(abs(x[1])<1e-9 for x in mot['motor_rps']) and all(abs(driver[k])<1e-9 for k in ('linear_x','linear_y','angular_z')))
        if not result['parked_zero_motors_verified']:result['passed']=False
    except Exception as e:result['robot_health_error']=str(e);result['passed']=False
    baseline.save(out/'result.json',result)
    n.destroy_node();rclpy.try_shutdown()
    if baseline.session()==session_dir:baseline.end_group('recorder')
    print(json.dumps({k:v for k,v in result.items() if k not in ('poses','commands','navcommands','gates')}),flush=True)
