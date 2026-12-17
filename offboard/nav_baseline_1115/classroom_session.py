"""Classroom mapping session; preparation never authorizes motion."""
import json, pathlib, subprocess, time, uuid, sys
import baseline as b
import mapping_session as mapping

def prepare():
    previous=b.session(); sid=uuid.uuid4().hex
    out=b.BASE/(time.strftime('%Y%m%d_%H%M%S')+'_classroom_mapping');out.mkdir()
    polygon=[[-.4,-.5],[9.4,-.5],[9.4,2.5],[7.0,2.5],[7.0,.5],[2.0,.5],[2.0,2.5],[-.4,2.5]]
    region=dict(confirmed=True,frame='odom',xmin=-.4,xmax=9.4,ymin=-.5,ymax=2.5,
                allowed_polygon=polygon,
                robot_radius=.30,session_id=sid,region_version=sid,
                source='User confirmed approximate classroom dimensions: width 9m, front corridor 1m, side bays 2m; bound to fresh origin at corridor left end, scan review required before motion',
                known_initial_footprint=dict(x=0.,y=0.,radius=.30,basis='user confirmed placement at classroom start'))
    meta=dict(session_id=sid,phase='classroom_mapping',site='classroom_lectern_front',
        started_at=time.time(),previous_session=str(previous),physical_A_binding_valid=False,
        fresh_mapping_origin_confirmed=True,mapping_region=region,motion_arm_attempted=False,
        speed_limits=dict(linear=.06,angular=.10),localization_max_range_m=8.,
        observation_points_deferred=True,initial_placement='front passage left end, centered, facing classroom right; user confirmed',
        nominal_dimensions_m=dict(classroom_width=9.,front_passage=1.,side_passage=2.),
        permitted_area='U-shaped front of classroom; no seating aisles',boundary_binding_verified=False)
    b.save(out/'manifest.json',meta);b.save(out/'region.json',region)
    subprocess.run(['tar','-czf',str(out/'computer_source_before.tgz'),'-C',str(b.ROOT),'trace_autonomy','robot_adapter/bringup_validation','autonomy_region.json'],check=True)
    b.remote('mkdir -p src/trace/backups/classroom_mapping; tar -czf src/trace/backups/classroom_mapping/'+sid+'.tgz -C src/trace trace_autonomy autonomy_region.json;')
    (b.BASE/'active_session.txt').write_text(str(out))
    result=subprocess.run(b.SSH+['sudo -n systemctl stop start_app_node.service'],capture_output=True,text=True,timeout=20)
    b.save(out/'factory_takeover.json',dict(returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    if result.returncode:raise RuntimeError('factory service stop failed')
    print('CLASSROOM_SESSION',out,flush=True)

if __name__=='__main__':
    stage=sys.argv[1]
    if stage=='prepare':prepare()
    elif stage=='start':mapping.start()
    elif stage=='save':mapping.save_map()
    elif stage=='stop':b.service_stop();b.end_group('collision_lifecycle');b.end_group('collision_monitor');b.stop()
    else:raise ValueError(stage)
