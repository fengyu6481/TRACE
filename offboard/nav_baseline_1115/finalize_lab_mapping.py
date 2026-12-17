"""Publish only evidenced mapping results; never controls the robot."""
import json,math,pathlib,time,hashlib,shutil
import numpy as np
import cv2
import baseline as b

r=b.session();meta=json.loads((r/'manifest.json').read_text())
mp=pathlib.Path(meta['reference_manifest']).parent;mm=json.loads((mp/'manifest.json').read_text())
reload=json.loads((mp/'reload_verification.json').read_text())
check=json.loads(pathlib.Path(meta['static_check_file']).read_text())
map_quality=bool(check.get('passed') and check.get('scan_map_distance',{}).get('fraction_within_10cm',0)>=.9
    and check.get('scan_map_distance',{}).get('rays',0)>=60)
state=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
last=state['last'];gate=last.get('/trace/gate_state',{});driver=last.get('/trace/driver_cmd',{});motors=last.get('/ros_robot_controller/set_motor',{})
stopped=bool(gate and not gate.get('armed') and driver and all(abs(driver.get(k,1))<1e-8 for k in ('linear_x','linear_y','angular_z'))
    and len(motors.get('motor_rps',[]))==4 and all(abs(v[1])<1e-8 for v in motors['motor_rps'])
    and abs(time.time()-state['stamp'])<5)
b.save(r/'final_stationary_verification.json',dict(checked_at=time.time(),passed=stopped,robot_state=state))
if not stopped:raise RuntimeError('fresh stopped state not verified')
grid=json.loads((mp/'raw_grid.json').read_text());ar=np.asarray(grid['data']).reshape(grid['height'],grid['width'])
im=np.full((*ar.shape,3),205,np.uint8);im[(ar>=0)&(ar<=25)]=250;im[ar>=65]=20
im=cv2.flip(im,0);scale=max(1,min(5,1400//max(im.shape[:2])));im=cv2.resize(im,None,fx=scale,fy=scale,interpolation=cv2.INTER_NEAREST)
transform=mm.get('map_from_odom');region=json.loads((r/'region.json').read_text())
def world(p):
    x,y=p[:2];tx,ty,a=transform
    return tx+math.cos(a)*x-math.sin(a)*y,ty+math.sin(a)*x+math.cos(a)*y
def pixel(p):
    x,y=p;return round((x-grid['origin'][0])/grid['resolution']*scale),round((grid['height']-1-(y-grid['origin'][1])/grid['resolution'])*scale)
motions=[json.loads(p.read_text()) for p in sorted(r.glob('motion_*_*.json'))]
if transform:
    pts=np.array([pixel(world(p)) for p in region['allowed_polygon']],np.int32);cv2.polylines(im,[pts],True,(220,140,0),2)
    for motion in motions:
        pts=np.array([pixel(world(row['pose'])) for row in motion.get('history',[])],np.int32)
        if len(pts)>1:cv2.polylines(im,[pts],False,(0,140,0),2)
    cv2.circle(im,pixel(world((0,0))),5,(0,0,255),-1)
preview=mp/'laboratory_map_trajectory.png';cv2.imwrite(str(preview),im)
coverage=bool(meta.get('coverage_route_completed',meta.get('route_completed')))
recovered=bool(coverage and not meta.get('route_completed'))
complete=bool(coverage and meta.get('probe_independently_accepted') and meta.get('static_check_passed') and map_quality
    and reload.get('passed') and mm.get('posegraph_saved') and transform)
meta.update(map_reload_verified=bool(reload.get('passed')),final_stationary_verified=stopped,
    mapping_status=('supervised_mobile_mapping_complete_with_recovery' if recovered else 'supervised_mobile_mapping_complete') if complete else 'partial_mapping_candidate',completed_at=time.time(),
    independent_metric_calibration=False,navigation_relocalization_validated=False,map_scan_quality_passed=map_quality)
mm.update(route_completed=bool(meta.get('route_completed')),coverage_route_completed=coverage,completed_with_recovery=recovered,reload_verified=bool(reload.get('passed')),
    current_map_eligible=complete,independent_metric_calibration=False)
b.save(mp/'manifest.json',mm);b.save(r/'manifest.json',meta)
if complete:
    registry=r.parent.parent/'current_map.json'
    if registry.exists():shutil.copy2(registry,r/'previous_current_map.json')
    b.save(registry,dict(map_id=mm['map_id'],map_yaml=mm['raw_map_yaml'],raw_map_yaml=mm['raw_map_yaml'],
        final_pose=mm['final_pose'],map_frame='map',map_from_odom=transform,region=region,
        exploration_status='bounded_supervised_mapping_completed_with_recovery' if recovered else 'bounded_supervised_mapping_route_complete',mapping_mode=mm['mode'],
        navigation_relocalization_validated=False,independent_metric_calibration=False,
        coordinate_quality='scan matched; independent metric calibration pending',manifest=str(mp/'manifest.json'),
        reload_verification=str(mp/'reload_verification.json'),posegraph=str(mp/'posegraph'),registered_at=time.time()))
probe=meta.get('probe_result',{});closure=motions[-1].get('final_pose') if motions else None
report=f'''# 实验室移动建图记录

日期：2026-11-19；会话：`{meta['session_id']}`。

状态：**{meta['mapping_status']}**。实际移动记录：{bool(meta.get('movement_started'))}；原始路线无中断完成：{bool(meta.get('route_completed'))}；含恢复段的路线覆盖完成：{coverage}；地图隔离重载通过：{bool(reload.get('passed'))}；停车检查通过：{stopped}。

场地为用户确认的3米×4米活动范围；初始底盘参考点距图中左边界、下边界各约0.40米，车头向图中上方。odom +x为初始前方、+y为初始左方。名义边界与保守0.30米车体包络单独登记，不作为测得墙体，也未把未知栅格填成自由区域。

短段验证成功：{probe.get('success',False)}；现场确认距离：{meta.get('probe_onsite_distance_m')}米。最终odom估计位姿：{closure}。该估计不是独立量尺验收结果。

地图ID：`{mm['map_id']}`；分辨率{mm['resolution']}米，尺寸{mm['width']}×{mm['height']}；已知/未知栅格：{mm['counts']['known']}/{mm['counts']['unknown']}。

地图：`{mp/'map.yaml'}`；预览：`{preview}`；位姿图已保存：{mm['posegraph_saved']}。

观察区域尚未登记，重复到达及跨会话重定位尚未验收。原始失败、静止检查、运动事件、图像与扫描记录保留在本会话目录。
'''
(r/'建图结果.md').write_text(report)
print(json.dumps(dict(session=str(r),status=meta['mapping_status'],map=str(mp/'map.yaml'),preview=str(preview),registered=complete,stopped=stopped)))
