#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""TRACE ROS1 host bringup check. Not autonomous navigation or measured-distance control."""
from __future__ import print_function
import argparse, ctypes, json, math, os, signal, subprocess, sys, time

class Timespec(ctypes.Structure):
    _fields_ = [('tv_sec', ctypes.c_long), ('tv_nsec', ctypes.c_long)]
libc = ctypes.CDLL('librt.so.1', use_errno=True)
def now():
    ts = Timespec()
    if libc.clock_gettime(1, ctypes.byref(ts)) != 0:
        raise RuntimeError('monotonic clock unavailable')
    return ts.tv_sec + ts.tv_nsec / 1e9

def write_json(path, value):
    temp = path + '.tmp'
    with open(temp, 'w') as stream:
        json.dump(value, stream, indent=2, sort_keys=True)
    os.rename(temp, path)

def watchdog(folder):
    import rospy
    from geometry_msgs.msg import Twist
    rospy.init_node('trace_stop_watchdog', anonymous=True, disable_signals=True)
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    write_json(os.path.join(folder, 'watchdog_ready.json'), {'pid': os.getpid(), 'ready_monotonic': now()})
    deadline = now() + 35.0
    while now() < deadline:
        try:
            with open(os.path.join(folder, 'heartbeat.json')) as stream:
                state = json.load(stream)
            if state['done'] or now() - state['monotonic'] > 0.65:
                break
        except (IOError, ValueError, KeyError):
            break
        time.sleep(0.05)
    for unused in range(40):
        pub.publish(Twist())
        time.sleep(0.05)
    write_json(os.path.join(folder, 'watchdog.json'), {'zero_publications': 40, 'completed_unix': time.time()})
    rospy.signal_shutdown('watchdog done')


def run(folder):
    import rospy, rosgraph, tf2_ros
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan, CompressedImage
    from std_msgs.msg import UInt16
    rospy.init_node('trace_bounded_drive', anonymous=True, disable_signals=True)
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    latest = {}; foreign = []; interrupted = [False]
    for sig in [signal.SIGINT, signal.SIGTERM]:
        signal.signal(sig, lambda a,b: interrupted.__setitem__(0, True))
    def save(key):
        def callback(msg): latest[key] = (now(), msg)
        return callback
    def command_callback(msg):
        caller = msg._connection_header.get('callerid', '')
        if caller.startswith('/trace_'): return
        if max(abs(msg.linear.x),abs(msg.linear.y),abs(msg.angular.z)) > 0.001:
            foreign.append({'caller': caller, 'values': [msg.linear.x,msg.linear.y,msg.angular.z]})
    subscriptions = [rospy.Subscriber('/scan',LaserScan,save('scan'),queue_size=1),
        rospy.Subscriber('/odom',Odometry,save('odom'),queue_size=1),
        rospy.Subscriber('/odom_raw',Odometry,save('odom_raw'),queue_size=1),
        rospy.Subscriber('/astra_cam/rgb/image_raw/compressed',CompressedImage,save('image'),queue_size=1),
        rospy.Subscriber('/ros_robot_controller/battery',UInt16,save('battery'),queue_size=1)]
    subscriptions += [rospy.Subscriber(topic,Twist,command_callback,queue_size=20) for topic in ['/cmd_vel','/jetauto_controller/cmd_vel']]
    buf = tf2_ros.Buffer(); listener = tf2_ros.TransformListener(buf)
    deadline = now()+8
    while now()<deadline and not all(k in latest for k in ['scan','odom','odom_raw','image','battery']): time.sleep(.05)
    if not all(k in latest for k in ['scan','odom','odom_raw','image','battery']):
        raise RuntimeError('Missing live sensors: '+str(sorted(latest)))
    transform = buf.lookup_transform('base_footprint',latest['scan'][1].header.frame_id,rospy.Time(0),rospy.Duration(4))
    q=transform.transform.rotation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    if abs(q.x)>.01 or abs(q.y)>.01: raise RuntimeError('Laser transform is not planar')
    def clearance():
        receipt, scan=latest['scan']; age=now()-receipt
        stamp_age=rospy.Time.now().to_sec()-scan.header.stamp.to_sec()
        if age>.5 or stamp_age<-.2 or stamp_age>.6: raise RuntimeError('Stale laser scan')
        if not any(math.isfinite(float(x)) if hasattr(math,'isfinite') else (not math.isnan(x) and not math.isinf(x)) for x in scan.ranges):
            raise RuntimeError('No finite laser returns')
        xs=[]; near=[]; coverage=0
        for i,r in enumerate(scan.ranges):
            a=scan.angle_min+i*scan.angle_increment+yaw
            wrapped=math.atan2(math.sin(a),math.cos(a))
            if abs(wrapped)<.55 and (not math.isnan(r)) and r>scan.range_min: coverage+=1
            if math.isnan(r) or math.isinf(r) or not scan.range_min<r<scan.range_max: continue
            x=transform.transform.translation.x+r*math.cos(a)
            y=transform.transform.translation.y+r*math.sin(a)
            if x>0 and abs(y)<.30:
                if x<=.20: near.append([x,y])
                else: xs.append(x)
        if near: raise RuntimeError('Obstacle inside near-front corridor')
        if coverage<5: raise RuntimeError('Insufficient forward laser coverage')
        return min(xs) if xs else None
    def odom_values(key):
        msg=latest[key][1]
        return {'x':msg.pose.pose.position.x,'y':msg.pose.pose.position.y,'vx':msg.twist.twist.linear.x,'wz':msg.twist.twist.angular.z}
    initial=clearance()
    publishers=rosgraph.Master(rospy.get_name()).getSystemState()[0]
    motor_sources=[nodes for topic,nodes in publishers if topic=='/ros_robot_controller/set_motor']
    if motor_sources != [['/jetauto_odom_publisher']]: raise RuntimeError('Unexpected motor publisher: '+str(motor_sources))
    state=rosgraph.Master(rospy.get_name()).getSystemState()
    subscribers=[nodes for topic,nodes in state[1] if topic=='/cmd_vel']
    allowed=set(['/jetauto_odom_publisher',rospy.get_name()])
    if not subscribers or '/jetauto_odom_publisher' not in subscribers[0] or set(subscribers[0])-allowed:
        raise RuntimeError('Unexpected cmd_vel subscribers: '+str(subscribers))
    connect_deadline=now()+3
    while pub.get_num_connections()<2 and now()<connect_deadline: time.sleep(.05)
    if pub.get_num_connections()<2: raise RuntimeError('Controller connection not ready')
    if latest['battery'][1].data < 10000: raise RuntimeError('Battery below conservative test cutoff 10 V')
    if initial is not None and initial<=.55: raise RuntimeError('Insufficient initial clearance')
    if abs(odom_values('odom')['vx'])>.01: raise RuntimeError('Robot not stationary at preflight')
    time.sleep(1)
    if foreign: raise RuntimeError('Other nonzero velocity source active')
    image=latest['image'][1]
    with open(os.path.join(folder,'before.jpg'),'wb') as stream: stream.write(bytes(image.data))
    summary={'kind':'bounded_forward_bringup','backend':'existing_host_ros1_melodic','speed_command_mps':.05,
        'maximum_nominal_distance_m':1.0,'maximum_drive_seconds':20.0,'obstacle_stop_x_from_base_m':.50,
        'corridor_half_width_m':.30,'initial_forward_min_x_m':initial,'initial_odom':odom_values('odom'),
        'battery_initial_mv':latest['battery'][1].data,'physical_distance_verified':False,
        'note':'odom_raw is integrated commanded velocity; filtered odom is not independent position ground truth',
        'started_unix':time.time()}
    write_json(os.path.join(folder,'heartbeat.json'),{'monotonic':now(),'done':False})
    watchlog=open(os.path.join(folder,'watchdog.log'),'w')
    child=subprocess.Popen([sys.executable,os.path.abspath(__file__),'--watchdog','--output',folder],stdout=watchlog,stderr=subprocess.STDOUT)
    ready_deadline=now()+6
    while not os.path.exists(os.path.join(folder,'watchdog_ready.json')):
        if child.poll() is not None or now()>ready_deadline: raise RuntimeError('Stop watchdog not ready')
        write_json(os.path.join(folder,'heartbeat.json'),{'monotonic':now(),'done':False})
        time.sleep(.05)
    write_json(os.path.join(folder,'heartbeat.json'),{'monotonic':now(),'done':False})
    started=now(); reason='maximum_command_budget'; sent=0
    log=open(os.path.join(folder,'samples.jsonl'),'w')
    try:
        if child.poll() is not None: raise RuntimeError('Stop watchdog failed to start')
        while now()-started<20.0:
            tick=now()
            if interrupted[0]: reason='operator_interrupt'; break
            if foreign: reason='other_nonzero_velocity_source'; break
            if child.poll() is not None: reason='watchdog_exited'; break
            if now()-latest['odom'][0]>.5: reason='stale_odometry'; break
            if now()-latest['battery'][0]>2: reason='stale_battery'; break
            if latest['battery'][1].data<10000: reason='battery_below_10V'; break
            distance=clearance()
            if distance is not None and distance<=.50: reason='front_clearance_stop'; break
            measured=odom_values('odom')
            if abs(measured['wz'])>.20: reason='unexpected_rotation'; break
            write_json(os.path.join(folder,'heartbeat.json'),{'monotonic':now(),'done':False})
            command=Twist(); command.linear.x=.05; pub.publish(command); sent+=1
            log.write(json.dumps({'elapsed_s':now()-started,'forward_min_x_m':distance,'odom':measured,'battery_mv':latest['battery'][1].data})+'\n');log.flush()
            if sent%20==0: print('DRIVE_PROGRESS',round(now()-started,2),'clearance',distance);sys.stdout.flush()
            time.sleep(max(0,.05-(now()-tick)))
    except Exception as e:
        reason='test_error:'+repr(e)
    finally:
        elapsed=now()-started
        write_json(os.path.join(folder,'heartbeat.json'),{'monotonic':now(),'done':True})
        for unused in range(40): pub.publish(Twist());time.sleep(.05)
        log.close()
        try: child.wait()
        finally: watchlog.close()
    image=rospy.wait_for_message('/astra_cam/rgb/image_raw/compressed',CompressedImage,timeout=5)
    with open(os.path.join(folder,'after.jpg'),'wb') as stream: stream.write(bytes(image.data))
    summary.update({'stop_reason':reason,'drive_loop_seconds':elapsed,'nominal_command_distance_m':min(elapsed,20)*.05,
        'nonzero_publications':sent,'final_odom':odom_values('odom'),'final_raw_odom':odom_values('odom_raw'),
        'final_forward_min_x_m':clearance(),'battery_final_mv':latest['battery'][1].data,
        'foreign_commands':foreign,'after_image_stamp':image.header.stamp.to_sec(),'completed_unix':time.time(),
        'controller_zero_state_confirmed':abs(odom_values('odom_raw')['vx'])<.001 and abs(odom_values('odom_raw')['wz'])<.001})
    write_json(os.path.join(folder,'summary.json'),summary)
    print('TRACE_TEST_RESULT',json.dumps(summary,sort_keys=True));sys.stdout.flush()
    rospy.signal_shutdown('test complete')

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--watchdog',action='store_true');parser.add_argument('--output',required=True)
    args=parser.parse_args()
    if args.watchdog: watchdog(args.output)
    else: run(args.output)
