"""Supervised mobile mapping, with existing checked odometry and collision gate."""
import argparse, hashlib, json, math, pathlib, signal, subprocess, sys, time, uuid
import baseline as b

def prepare():
    previous = b.session()
    sid = uuid.uuid4().hex
    out = b.BASE / (time.strftime('%Y%m%d_%H%M%S') + '_mobile_mapping')
    out.mkdir()
    region = dict(confirmed=True, frame='odom', xmin=-.5, xmax=2., ymin=-1., ymax=1.,
                  robot_radius=.30, session_id=sid, region_version=sid,
                  source='2026-11-16 user explicitly confirmed supervision and current-heading bounds forward2 back0.5 left1 right1',
                  known_initial_footprint=dict(x=0., y=0., radius=.30, basis='current stationary physical chassis'))
    meta = dict(session_id=sid, phase='mobile_mapping', started_at=time.time(),
                previous_session=str(previous), physical_A_binding_valid=False,
                fresh_mapping_origin_confirmed=True, mapping_region=region,
                motion_arm_attempted=False, speed_limits=dict(linear=.06, angular=.10),
                localization_max_range_m=8., observation_points_deferred=True)
    b.save(out/'manifest.json', meta)
    b.save(out/'region.json', region)
    subprocess.run(['tar','-czf',str(out/'computer_source_before.tgz'),'-C',str(b.ROOT),
                    'trace_autonomy','robot_adapter/bringup_validation','autonomy_region.json'],check=True)
    b.remote('mkdir -p src/trace/backups/mobile_mapping; tar -czf src/trace/backups/mobile_mapping/'+sid+'.tgz -C src/trace trace_autonomy autonomy_region.json;')
    (b.BASE/'active_session.txt').write_text(str(out))
    print('MAPPING_SESSION', out, flush=True)

def start():
    meta=json.loads((b.session()/'manifest.json').read_text())
    b.LOCALIZATION_RANGE=float(meta.get('localization_max_range_m',8.))
    if meta.get('robot_runtime') and (b.session()/'tunnel.process.json').exists() and not (b.session()/'computer_bridge.process.json').exists():
        # Resume the already-started, still disarmed hardware after a launcher error.
        b.spawn('computer_bridge',['ros2','run','trace_autonomy','offboard_bridge','--role','computer','--port','28765'])
        end=time.monotonic()+45
        while time.monotonic()<end:
            try:
                h=json.loads((b.session()/'computer_bridge_health.json').read_text())
                if time.time()-h['stamp']<3 and h['connected'] and h['image_connected'] and h['clock_offset'] is not None and h['clock_rtt']<.1 and h.get('clock_sync_age',99)<2.:break
            except (FileNotFoundError,json.JSONDecodeError):pass
            time.sleep(.2)
        else:raise RuntimeError('sensor link clock timeout; remains disarmed')
        end=time.monotonic()+35
        while time.monotonic()<end:
            query="import json,pathlib,time;r=pathlib.Path("+repr(meta['robot_runtime'])+");d={k:json.loads((r/k).read_text()) if (r/k).exists() else {} for k in ('robot_health.json','robot_bridge_health.json')};d['now']=time.time();print(json.dumps(d))"
            state=json.loads(b.remote_python(query,timeout=12))
            if b.sensors_ready(state['robot_health.json'],state['robot_bridge_health.json'],state['now']):
                b.save(b.session()/'sensor_startup_acceptance.json',state);break
            time.sleep(.5)
        else:raise RuntimeError('hardware sensors timeout; remains disarmed')
        b.spawn('image_processing',['ros2','run','trace_autonomy','image_processing','--ros-args','-p','use_sim_time:=true'])
        b.spawn('line_odometry',['python3','-m','trace_autonomy.line_odometry','--ros-args','-p','use_sim_time:=true','-p','max_range:='+str(b.ODOMETRY_RANGE)])
        b.spawn('odom_guard',['ros2','run','trace_autonomy','laser_odom_guard','--ros-args','-p','use_sim_time:=true','-p','input_topic:=/trace/line/odom'])
        b.spawn('scan_sync',['ros2','run','trace_autonomy','scan_sync','--ros-args','-p','use_sim_time:=true'])
        b.spawn('depth_obstacles',['ros2','run','trace_autonomy','depth_obstacles','--ros-args','-p','use_sim_time:=true'])
    else:b.start()
    import yaml
    out=b.session()
    cfg=yaml.safe_load((b.ROOT/'trace_autonomy/config/slam.yaml').read_text())
    # Humble's outer scan gate uses translation only. Preserve rotation views;
    # time/heading gates still limit updates, verified by real scan replay.
    cfg['slam_toolbox']['ros__parameters'].update(minimum_travel_distance=0.,
        minimum_travel_heading=.05, max_laser_range=8., do_loop_closing=True)
    path=out/'mobile_slam.yaml';path.write_text(yaml.safe_dump(cfg))
    b.spawn('mapping',['ros2','run','slam_toolbox','async_slam_toolbox_node','--ros-args','--params-file',str(path)])
    b.spawn('collision_monitor',['ros2','run','nav2_collision_monitor','collision_monitor','--ros-args',
        '--params-file',str(b.ROOT/'trace_autonomy/config/nav2.yaml')])
    b.spawn('collision_lifecycle',['ros2','run','nav2_lifecycle_manager','lifecycle_manager','--ros-args',
        '-r','__node:=mapping_collision_lifecycle','-p','use_sim_time:=true','-p','autostart:=true',
        '-p',"node_names:=['collision_monitor']",'-p','bond_timeout:=4.0'])
    recorder=b.record(600)
    time.sleep(1.)
    if recorder.poll() is not None:raise RuntimeError('raw recorder exited; remain disarmed')
    print('LIVE_MAPPING_STARTED_DISARMED',flush=True)

def save_map():
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from nav_msgs.msg import OccupancyGrid
    from tf2_ros import Buffer,TransformListener
    from slam_toolbox.srv import SerializePoseGraph
    out=b.session();mp=out/('map_'+time.strftime('%H%M%S'));mp.mkdir()
    rclpy.init();n=rclpy.create_node('mobile_map_export',parameter_overrides=[Parameter('use_sim_time',value=True)])
    grids=[];tf=Buffer();tl=TransformListener(tf,n)
    sub=n.create_subscription(OccupancyGrid,'/map',lambda m:grids.append(m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end=time.monotonic()+10
    while (not grids or time.monotonic()<end-7) and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
    if not grids:raise RuntimeError('no live map to export')
    m=grids[-1]
    b.save(mp/'raw_grid.json',dict(width=m.info.width,height=m.info.height,resolution=m.info.resolution,
        origin=[m.info.origin.position.x,m.info.origin.position.y],data=list(m.data)))
    result=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',str(mp/'map'),
        '--ros-args','-p','use_sim_time:=true','-p','map_subscribe_transient_local:=true','-p','save_map_timeout:=10.0',
        '-p','free_thresh_default:=0.196'],capture_output=True,text=True,timeout=25)
    (mp/'save.log').write_text(result.stdout+result.stderr)
    if result.returncode:raise RuntimeError('map_saver failed '+result.stderr)
    import yaml
    map_params=yaml.safe_load((mp/'map.yaml').read_text())
    map_params['origin']=[m.info.origin.position.x,m.info.origin.position.y,0.]
    (mp/'map.yaml').write_text(yaml.safe_dump(map_params,sort_keys=False))
    region=json.loads((out/'region.json').read_text());polygon=region.get('allowed_polygon') if region.get('clip_export',True) else None
    if region.get('allowed_polygon') and not region.get('clip_export',True):
        b.save(mp/'allowed_region.json',dict(frame='odom',allowed_polygon=region['allowed_polygon'],
            robot_radius=region['robot_radius'],boundary_source=region['source'],
            not_a_measured_obstacle=True,raw_map_not_clipped=True))
    if polygon:
        import cv2,numpy as np
        from region_geometry import contains
        image=cv2.imread(str(mp/'map.pgm'),cv2.IMREAD_GRAYSCALE)
        h,w=image.shape;res=m.info.resolution;origin=m.info.origin.position
        oq=m.info.origin.orientation;oyaw=2*math.atan2(oq.z,oq.w)
        for row in range(h):
            gy=h-row-1
            for col in range(w):
                lx=(col+.5)*res;ly=(gy+.5)*res
                wx=origin.x+math.cos(oyaw)*lx-math.sin(oyaw)*ly
                wy=origin.y+math.sin(oyaw)*lx+math.cos(oyaw)*ly
                if not contains(polygon,(wx,wy)):image[row,col]=205
        cv2.imwrite(str(mp/'classroom_local.pgm'),image)
        local_params=dict(map_params);local_params['image']='classroom_local.pgm'
        (mp/'classroom_local.yaml').write_text(yaml.safe_dump(local_params,sort_keys=False))
        b.save(mp/'allowed_region.json',dict(frame='odom',allowed_polygon=polygon,robot_radius=region['robot_radius'],
            boundary_source=region['source'],not_a_measured_obstacle=True))
    graph=n.create_client(SerializePoseGraph,'/slam_toolbox/serialize_map');graph_saved=False
    if graph.wait_for_service(timeout_sec=3):
        req=SerializePoseGraph.Request();req.filename=str(mp/'posegraph');f=graph.call_async(req)
        rclpy.spin_until_future_complete(n,f,timeout_sec=12)
        graph_saved=bool(f.done() and f.result() is not None and f.result().result==0)
    pose=None;map_from_odom=None
    try:
        t=tf.lookup_transform('map','base_footprint',rclpy.time.Time()).transform
        pose=[t.translation.x,t.translation.y,2*math.atan2(t.rotation.z,t.rotation.w)]
    except Exception:pass
    try:
        t=tf.lookup_transform('map','odom',rclpy.time.Time()).transform
        map_from_odom=[t.translation.x,t.translation.y,2*math.atan2(t.rotation.z,t.rotation.w)]
    except Exception:pass
    counts=dict(known=sum(v>=0 for v in m.data),free=sum(v==0 for v in m.data),occupied=sum(v>=65 for v in m.data),unknown=sum(v<0 for v in m.data))
    session_meta=json.loads((out/'manifest.json').read_text())
    mobile_mapping_started=bool(session_meta.get('movement_started')) if session_meta.get('phase')=='laboratory_mapping' else bool(session_meta.get('motion_arm_attempted'))
    map_mode='supervised_mobile_lidar_slam' if mobile_mapping_started else 'supervised_static_lidar_candidate'
    meta=dict(map_id=uuid.uuid4().hex,created_at=time.time(),mode=map_mode,
        static_snapshot_only=not mobile_mapping_started,route_completed=bool(session_meta.get('route_completed')),
        coverage_route_completed=bool(session_meta.get('coverage_route_completed',session_meta.get('route_completed'))),
        full_u_area_coverage=bool(session_meta.get('route_completed') and session_meta.get('phase')=='classroom_mapping'),
        boundary_binding_verified=bool(session_meta.get('boundary_binding_verified')),
        raw_map_yaml=str(mp/'map.yaml'),final_pose=pose,map_from_odom=map_from_odom,posegraph_saved=graph_saved,
        resolution=m.info.resolution,width=m.info.width,height=m.info.height,counts=counts,
        region_version=json.loads((out/'region.json').read_text())['region_version'],
        navigation_relocalization_validated=False,observation_points_deferred=True,
        clipped_map_yaml=str(mp/'classroom_local.yaml') if polygon else None,
        allowed_polygon=region.get('allowed_polygon'),allowed_polygon_frame='odom',boundary_is_user_estimate=True)
    meta['hashes']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in mp.iterdir() if p.is_file()}
    b.save(mp/'manifest.json',meta)
    manifest=json.loads((out/'manifest.json').read_text());manifest.update(map_id=meta['map_id'],reference_manifest=str(mp/'manifest.json'),map_saved_at=time.time(),mapping_final_pose=pose,
        mapping_status=('mobile_mapping_complete_with_recovery' if session_meta.get('coverage_route_completed') and not session_meta.get('route_completed') else 'mobile_mapping_complete' if session_meta.get('route_completed') else 'mobile_mapping_partial') if mobile_mapping_started else 'partial_static_mapping_candidate')
    b.save(out/'manifest.json',manifest)
    n.destroy_node();rclpy.try_shutdown();print('MAP_SAVED',json.dumps(meta),flush=True)

def drive(route,reverse_distance=.20,scan_angle=120.):
    if not 0<reverse_distance<=.20:raise ValueError('short reverse distance must be in (0,0.20] m')
    if not 0<scan_angle<=120:raise ValueError('scan angle out of range')
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    from std_srvs.srv import SetBool,Trigger
    rclpy.init();n=rclpy.create_node('supervised_mapping_route',parameter_overrides=[Parameter('use_sim_time',value=True)])
    pub=n.create_publisher(Twist,'/trace/nav_cmd',1)
    arm=n.create_client(SetBool,'/trace/arm');stop=n.create_client(Trigger,'/trace/stop')
    state=dict(pose=None,odom_at=0.,depth_stamp=0.,gate={},requested=None,requested_at=0.)
    history=[];events=[];armed=False;success=False
    def odom(m):
        p=m.pose.pose.position;q=m.pose.pose.orientation
        state.update(pose=[p.x,p.y,2*math.atan2(q.z,q.w)],odom_at=time.monotonic())
    def depth(m):state['depth_stamp']=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    def gate(m):state['gate']=json.loads(m.data)
    def requested(m):state.update(requested=[m.linear.x,m.angular.z],requested_at=time.monotonic())
    subs=[n.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data),
        n.create_subscription(PointCloud2,'/trace/depth/points',depth,QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE)),
        n.create_subscription(String,'/trace/gate_state',gate,qos_profile_sensor_data),
        n.create_subscription(Twist,'/trace/cmd_requested',requested,qos_profile_sensor_data)]
    def pump(sec):
        until=time.monotonic()+sec
        while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.01)
    def command(v=0.,w=0.):
        msg=Twist();msg.linear.x=v;msg.angular.z=w;pub.publish(msg)
    def call(c,req):
        if not c.wait_for_service(timeout_sec=3):raise RuntimeError('missing_service:'+c.srv_name)
        f=c.call_async(req);until=time.monotonic()+4
        while not f.done() and time.monotonic()<until:command();pump(.03)
        if not f.done() or not f.result().success:raise RuntimeError('service_failed:'+str(f.result() if f.done() else 'timeout'))
        return f.result()
    def fresh():
        age=n.get_clock().now().nanoseconds*1e-9-state['depth_stamp']
        if not state['pose'] or time.monotonic()-state['odom_at']>.5:raise RuntimeError('odometry_stale')
        if not 0<=age<.5:raise RuntimeError('depth_stale')
        if (b.ROOT/'data/localization_fault.json').exists():raise RuntimeError('localization_fault_latched')
        if time.monotonic()-state['requested_at']>.4:raise RuntimeError('collision_monitor_stale')
        x,y,_=state['pose']
        if route=='u_shape':
            from region_geometry import motion_safe
            if not motion_safe(region,x,y,state['pose'][2],0.,0.):raise RuntimeError('mapping_region_margin')
        elif not -.19<=x<=1.69 or not -.69<=y<=.69:raise RuntimeError('mapping_region_margin')
    def wrap(a):return math.atan2(math.sin(a),math.cos(a))
    try:
        if route=='u_shape':
            from region_geometry import segment_safe,motion_safe,polygon
            region=json.loads((b.session()/'region.json').read_text());polygon(region)
            targets=[(.45,0.),(.45,1.70),(1.60,1.70),(1.60,0.),
                     (7.40,0.),(7.40,1.70),(8.30,1.70),(8.30,0.),
                     (7.40,0.),(1.60,0.),(.45,0.),(0.,0.)]
            route_points=[(0.,0.)]+targets
            if any(not segment_safe(region,a,c) for a,c in zip(route_points,route_points[1:])):
                raise RuntimeError('u_shape_route_outside_allowed_polygon')
        end=time.monotonic()+12
        while time.monotonic()<end:
            if state['gate'].get('armed'):raise RuntimeError('must_start_disarmed')
            command(-.02 if route=='reverse' else .02,0.);pump(.05)
            if state['pose'] and state['gate'] and state['depth_stamp'] and state['requested_at'] and abs(state['requested'][0])>.001:break
        fresh()
        if not state['requested'] or abs(state['requested'][0])<.001:raise RuntimeError('collision_monitor_blocks_requested_motion')
        if state['gate'].get('armed'):raise RuntimeError('must_start_disarmed')
        if route=='u_shape' and not motion_safe(region,*state['pose'],.02,0.):
            raise RuntimeError('initial_motion_prediction_outside_allowed_polygon')
        meta=json.loads((b.session()/'manifest.json').read_text());meta['motion_arm_attempted']=True;b.save(b.session()/'manifest.json',meta)
        res=call(arm,SetBool.Request(data=True));armed=True;started=time.monotonic();print('MAPPING_MOVING',route,state['pose'],flush=True)
        if route!='u_shape':targets=[(1.15,0.),(1.15,.50),(.10,.50),(.10,.05)] if route=='rectangle' else []
        initial=state['pose'].copy();index=0;spin_total=0.;previous_yaw=initial[2];last_progress=time.monotonic();last_pose=initial;last_report=0.
        max_seconds=780. if route=='u_shape' else 260. if targets else 12. if route=='reverse' else 28. if route=='scan' else 85.
        while time.monotonic()-started<max_seconds:
            fresh();x,y,a=state['pose'];spin_total+=wrap(a-previous_yaw);previous_yaw=a
            if targets:
                tx,ty=targets[index];d=math.hypot(tx-x,ty-y)
                if d<.07:
                    events.append(dict(target=index,pose=state['pose'],time=time.time()));index+=1
                    print('MAPPING_WAYPOINT',index,state['pose'],flush=True)
                    if index==len(targets):success=True;break
                    continue
                error=wrap(math.atan2(ty-y,tx-x)-a)
                w=max(-.10,min(.10,.9*error));v=min(.06,max(.025,.45*d)) if abs(error)<.18 else 0.
            elif route=='reverse':
                dx,dy=x-initial[0],y-initial[1]
                backward=-(dx*math.cos(initial[2])+dy*math.sin(initial[2]))
                cross=-dx*math.sin(initial[2])+dy*math.cos(initial[2])
                if abs(cross)>.06 or abs(wrap(a-initial[2]))>.12:raise RuntimeError('reverse_heading_or_lateral_drift')
                if backward>=reverse_distance:success=True;break
                v=-.03;w=0.
            else:
                if spin_total>=(math.radians(scan_angle) if route=='scan' else 2*math.pi-.08):success=True;break
                v=0.;w=.10
            if route=='u_shape' and not motion_safe(region,x,y,a,v,w):
                raise RuntimeError('predicted_motion_outside_allowed_polygon')
            command(v,w);pump(.05)
            if time.monotonic()-started>2 and not state['gate'].get('armed',False):raise RuntimeError('gate_disarmed:'+str(state['gate']))
            if math.hypot(x-last_pose[0],y-last_pose[1])>.02 or abs(wrap(a-last_pose[2]))>.04:
                last_progress=time.monotonic();last_pose=state['pose'].copy()
            if time.monotonic()-last_progress>7:raise RuntimeError('motion_blocked_no_progress')
            if time.monotonic()-last_report>2:
                row=dict(time=time.time(),pose=state['pose'].copy(),target=index,spin_total=spin_total,gate=state['gate']);history.append(row)
                b.save(b.session()/'mapping_motion_live.json',row);last_report=time.monotonic()
        if not success:raise RuntimeError('mapping_route_timeout')
    except Exception as e:
        events.append(dict(error=str(e),time=time.time()));print('MAPPING_STOP_REASON',str(e),flush=True)
    finally:
        command()
        try:r=call(stop,Trigger.Request());events.append(dict(stop=r.message,success=r.success))
        except Exception as e:events.append(dict(stop_error=str(e)))
        for _ in range(8):command();pump(.05)
        b.save(b.session()/('motion_'+time.strftime('%H%M%S')+'_'+route+'.json'),dict(success=success,history=history,events=events,final_pose=state['pose']))
        print('MAPPING_MOTION_FINISHED',json.dumps(dict(success=success,events=events,pose=state['pose'])),flush=True)
        n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('stage');p.add_argument('--route',default='rectangle',choices=['u_shape','rectangle','spin','reverse','scan']);p.add_argument('--distance',type=float,default=.20);p.add_argument('--scan-angle',type=float,default=120.);a=p.parse_args()
    if a.stage=='prepare':prepare()
    elif a.stage=='start':start()
    elif a.stage=='save':save_map()
    elif a.stage=='drive':drive(a.route,a.distance,a.scan_angle)
    elif a.stage=='stop':
        b.service_stop();b.end_group('collision_lifecycle');b.end_group('collision_monitor');b.stop()
    else:raise ValueError(a.stage)
