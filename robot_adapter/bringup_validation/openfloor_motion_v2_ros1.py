#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""TRACE ROS1 host bringup check. Bounded supervised turn extension; not autonomous navigation or measured-distance control."""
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


def run(folder, direction, seconds, speed, supervised):
    import rospy,rosgraph,tf2_ros
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan,CompressedImage
    from std_msgs.msg import UInt16
    turning=direction in ['left','right']
    if direction not in ['forward','reverse','left','right'] or not 0<seconds<=20 or not 0<speed<=(.18 if turning else .08):raise RuntimeError('Pulse exceeds allowed limits')
    if (turning or direction=='reverse') and not supervised:raise RuntimeError('Turn/reverse requires onsite supervision')
    if direction=='reverse' and not supervised:raise RuntimeError('Reverse needs onsite supervision')
    if not os.path.isdir(folder):os.makedirs(folder)
    if os.path.exists(os.path.join(folder,'summary.json')):raise RuntimeError('Refuse repeat event directory')
    rospy.init_node('trace_short_patrol',anonymous=True,disable_signals=True)
    pub=rospy.Publisher('/cmd_vel',Twist,queue_size=1)
    latest={};foreign=[];interrupted=[False]
    def save(key):
        def cb(msg):latest[key]=(now(),msg)
        return cb
    def other(msg):
        caller=msg._connection_header.get('callerid','')
        if caller!=rospy.get_name() and not caller.startswith('/trace_stop_watchdog_') and max(abs(msg.linear.x),abs(msg.linear.y),abs(msg.angular.z))>.001:foreign.append(caller)
    subs=[rospy.Subscriber('/scan',LaserScan,save('scan'),queue_size=1),rospy.Subscriber('/odom_raw',Odometry,save('raw'),queue_size=1),rospy.Subscriber('/odom',Odometry,save('odom'),queue_size=1),rospy.Subscriber('/astra_cam/rgb/image_raw/compressed',CompressedImage,save('image'),queue_size=1),rospy.Subscriber('/ros_robot_controller/battery',UInt16,save('battery'),queue_size=1)]
    subs += [rospy.Subscriber(topic,Twist,other,queue_size=20) for topic in ['/cmd_vel','/jetauto_controller/cmd_vel']]
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,lambda a,b:interrupted.__setitem__(0,True))
    buf=tf2_ros.Buffer();listener=tf2_ros.TransformListener(buf)
    deadline=now()+8
    while now()<deadline and not all(k in latest for k in ['scan','raw','odom','image','battery']):time.sleep(.05)
    if not all(k in latest for k in ['scan','raw','odom','image','battery']):raise RuntimeError('Live sensors missing')
    t=buf.lookup_transform('base_footprint',latest['scan'][1].header.frame_id,rospy.Time(0),rospy.Duration(4))
    q=t.transform.rotation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    if abs(q.x)>.01 or abs(q.y)>.01:raise RuntimeError('Laser plane not verified')
    sign=1 if direction in ['forward','left'] else -1;threshold=.40 if sign==1 else .35
    def guard():
        receipt,s=latest['scan'];age=now()-receipt;stamp_age=rospy.Time.now().to_sec()-s.header.stamp.to_sec()
        if age>.5 or stamp_age<-.2 or stamp_age>.6:raise RuntimeError('Stale scan')
        distances=[];near=[];rays=0;finite=0;radial=[]
        for i,r in enumerate(s.ranges):
            a=s.angle_min+i*s.angle_increment+yaw
            center=0 if sign==1 else math.pi
            diff=math.atan2(math.sin(a-center),math.cos(a-center))
            if abs(diff)<.6 and not math.isnan(r) and r>s.range_min:rays+=1
            if math.isnan(r) or math.isinf(r) or not s.range_min<r<s.range_max:continue
            x=t.transform.translation.x+r*math.cos(a);y=t.transform.translation.y+r*math.sin(a)
            radial.append(math.hypot(x,y))
            if abs(diff)<.6:finite+=1
            distance=sign*x
            if abs(y)<.25 and distance>0:
                if distance<=.20:near.append([x,y])
                else:distances.append(distance)
        if rays<5:raise RuntimeError('Insufficient directional scan coverage')
        if turning and radial and min(radial)<.50:raise RuntimeError('Obstacle inside turn swept-clearance radius')
        if not turning and near:raise RuntimeError('Near obstacle in movement corridor')
        if not turning and sign==1 and finite<3:raise RuntimeError('Forward scan has no reliable finite returns')
        if turning and len(radial)<10:raise RuntimeError('Insufficient finite laser returns for turning')
        return {'nearest_from_base_m':min(distances) if distances else None,'finite_directional_returns':finite,'blind_or_no_return':finite==0,'nearest_radial_m':min(radial) if radial else None,'rear_blind_accepted_with_onsite_supervision':supervised}
    state=rosgraph.Master(rospy.get_name()).getSystemState()
    motors=[n for topic,n in state[0] if topic=='/ros_robot_controller/set_motor']
    if motors!=[['/jetauto_odom_publisher']]:raise RuntimeError('Unexpected motor writer')
    sinks=[n for topic,n in state[1] if topic=='/cmd_vel']
    if not sinks or set(sinks[0])-set(['/jetauto_odom_publisher',rospy.get_name()]):raise RuntimeError('Unexpected command subscriber')
    deadline=now()+3
    while pub.get_num_connections()<2 and now()<deadline:time.sleep(.05)
    if pub.get_num_connections()<2:raise RuntimeError('Controller not connected')
    time.sleep(.5)
    initial=guard()
    if not turning and initial['nearest_from_base_m'] is not None and initial['nearest_from_base_m']<=threshold:raise RuntimeError('Insufficient directional clearance '+str(initial))
    if latest['battery'][1].data<10000:raise RuntimeError('Battery below 10 V')
    if abs(latest['raw'][1].twist.twist.linear.x)>.001 or foreign:raise RuntimeError('Other active motion')
    write_json(os.path.join(folder,'heartbeat.json'),{'monotonic':now(),'done':False})
    watchlog=open(os.path.join(folder,'watchdog.log'),'w')
    child=subprocess.Popen([sys.executable,os.path.abspath(__file__),'--watchdog','--output',folder],stdout=watchlog,stderr=subprocess.STDOUT)
    deadline=now()+6
    while not os.path.exists(os.path.join(folder,'watchdog_ready.json')):
        if child.poll() is not None or now()>deadline:raise RuntimeError('Watchdog failed')
        write_json(os.path.join(folder,'heartbeat.json'),{'monotonic':now(),'done':False});time.sleep(.05)
    start=now();count=0;last_capture=0;capture_count=0;reason='pulse_budget_complete';log=open(os.path.join(folder,'samples.jsonl'),'w')
    try:
        while now()-start<seconds:
            tick=now()
            if now()-last_capture>.8 and 'image' in latest and now()-latest['image'][0]<.6:
                frame=latest['image'][1];stem=os.path.join(folder,'sweep_%03d'%capture_count)
                with open(stem+'.jpg','wb') as out:out.write(bytes(frame.data))
                pose=None
                try:
                    tr=buf.lookup_transform('map','base_footprint',frame.header.stamp,rospy.Duration(.05));pose=[tr.transform.translation.x,tr.transform.translation.y,tr.transform.rotation.z,tr.transform.rotation.w]
                except Exception:pass
                write_json(stem+'.json',{'image_capture_unix':frame.header.stamp.to_sec(),'robot_map_pose':pose,'object_map_position':None,'mode':'moving_frame_not_stationary','direction':direction})
                last_capture=now();capture_count+=1
            if interrupted[0]:reason='operator_interrupt';break
            if foreign:reason='other_nonzero_command';break
            if child.poll() is not None:reason='watchdog_exited';break
            if any(now()-latest[k][0]>.5 for k in ['scan','raw','odom']):reason='stale_sensor';break
            if now()-latest['battery'][0]>2 or latest['battery'][1].data<10000:reason='battery_guard';break
            clearance=guard()
            if not turning and clearance['nearest_from_base_m'] is not None and clearance['nearest_from_base_m']<=threshold:reason='obstacle_guard';break
            if abs(latest['odom'][1].twist.twist.angular.z)>(.30 if turning else .2):reason='unexpected_rotation';break
            write_json(os.path.join(folder,'heartbeat.json'),{'monotonic':now(),'done':False})
            msg=Twist()
            if turning:msg.angular.z=sign*speed
            else:msg.linear.x=sign*speed
            pub.publish(msg);count+=1
            log.write(json.dumps({'elapsed_s':now()-start,'direction':direction,'clearance':clearance})+'\n');log.flush()
            time.sleep(max(0,.05-(now()-tick)))
    except Exception as exc:reason='error:'+repr(exc)
    finally:
        elapsed=now()-start
        write_json(os.path.join(folder,'heartbeat.json'),{'monotonic':now(),'done':True})
        for unused in range(30):pub.publish(Twist());time.sleep(.05)
        log.close();child.wait();watchlog.close()
    raw=rospy.wait_for_message('/odom_raw',Odometry,timeout=3)
    summary={'direction':direction,'speed_command_value':sign*speed,'moving_frames':capture_count,'pulse_budget_seconds':seconds,'elapsed_seconds':elapsed,'nominal_command_distance_m':0 if turning else min(elapsed,seconds)*speed,'nominal_command_angle_rad':sign*min(elapsed,seconds)*speed if turning else 0,'speed_units':'rad/s' if turning else 'm/s','nonzero_publications':count,'stop_reason':reason,'initial_clearance':initial,'final_clearance':guard(),'rear_unknown_accepted_only_with_onsite_supervision':direction=='reverse' or turning,'controller_zero_state_confirmed':abs(raw.twist.twist.linear.x)<.001 and abs(raw.twist.twist.angular.z)<.001,'physical_distance_measured':False,'backend':'existing_host_ros1_melodic','foreign_commands':foreign}
    write_json(os.path.join(folder,'summary.json'),summary)
    image=rospy.wait_for_message('/astra_cam/rgb/image_raw/compressed',CompressedImage,timeout=4)
    with open(os.path.join(folder,'observation.jpg'),'wb') as stream:stream.write(bytes(image.data))
    write_json(os.path.join(folder,'observation.json'),{'image_capture_unix':image.header.stamp.to_sec(),'frame_id':image.header.frame_id,'image_bytes':len(image.data),'sampling_mode':'stationary_after_supervised_timed_patrol','motion':summary,'map_pose':None,'viewpoint_repeatability':'approximate_timed_return_not_localized'})
    print('PATROL_SEGMENT_RESULT',json.dumps(summary));sys.stdout.flush()
    rospy.signal_shutdown('segment complete')

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--watchdog',action='store_true');parser.add_argument('--output',required=True);parser.add_argument('--direction',choices=['forward','reverse','left','right']);parser.add_argument('--seconds',type=float,default=2.5);parser.add_argument('--speed',type=float,default=.04);parser.add_argument('--supervised-reverse-confirmed',action='store_true');args=parser.parse_args()
    if args.watchdog:watchdog(args.output)
    else:run(args.output,args.direction,args.seconds,args.speed,args.supervised_reverse_confirmed)
