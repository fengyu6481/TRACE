"""Describe the verified static partial map without promoting it as site map."""
import json,pathlib,time,subprocess
import cv2,numpy as np
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent
mapmeta=json.loads((mp/'manifest.json').read_text());reload=json.loads((mp/'reload_verification.json').read_text())
if not reload.get('passed'):raise RuntimeError('map reload did not pass')
mapmeta['mode']='supervised_static_lidar_candidate'
mapmeta['static_snapshot_only']=True
mapmeta['full_u_area_coverage']=False
b.save(mp/'manifest.json',mapmeta)
grid=json.loads((mp/'raw_grid.json').read_text());a=np.asarray(grid['data'],dtype=np.int16).reshape(grid['height'],grid['width'])
im=np.empty((a.shape[0],a.shape[1],3),np.uint8);im[:]=[205,205,205];im[a==0]=[250,250,250];im[a>=65]=[20,20,20]
im=cv2.resize(im,None,fx=5,fy=5,interpolation=cv2.INTER_NEAREST)
cv2.circle(im,(round((0-grid['origin'][0])/grid['resolution']*5),round((grid['height']-0.5-grid['origin'][1]/grid['resolution'])*5)),20,(0,0,255),2)
cv2.imwrite(str(mp/'classroom_static_candidate.png'),cv2.flip(im,0))
state=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
last=state['last'];processes=b.remote('ps -eo pid,args;')
control=[x for x in processes.splitlines() if any(k in x for k in ('trace_autonomy','ros_robot_controller','slam_toolbox','start_app_node.service'))]
shutdown=dict(checked_at=time.time(),gate=last.get('/trace/gate_state'),driver=last.get('/trace/driver_cmd'),motors=last.get('/ros_robot_controller/set_motor'),remaining_relevant_processes=control,monitor_is_last_pre_shutdown_sample=True)
shutdown['passed']=bool(shutdown['gate'] and not shutdown['gate'].get('armed') and all(abs(x[1])<1e-8 for x in shutdown['motors']['motor_rps']) and not control)
b.save(r/'shutdown_verified.json',shutdown)
if not shutdown['passed']:raise RuntimeError('vehicle not proven stopped')
checks=[json.loads(p.read_text()) for p in sorted(r.glob('static_check_*.json'))]
data_checks=[c for c in checks if '/scan_raw' in c.get('topics',{})]
scan_gaps=[c['topics']['/scan_raw']['max_gap'] for c in data_checks if c['topics']['/scan_raw'].get('max_gap') is not None]
depth_gaps=[c['topics']['/trace/depth/points']['max_gap'] for c in data_checks if c['topics'].get('/trace/depth/points',{}).get('max_gap') is not None]
snapshots=sorted(r.glob('snapshot_*'))
scan_path=snapshots[-1]/'scan_odom.json'
scan=json.loads(scan_path.read_text());points=np.asarray(scan['points'],dtype=float)
cluster=points[(points[:,0]>=.8)&(points[:,0]<=1.5)&(points[:,1]>=.3)&(points[:,1]<=2.2)]
cluster_bounds=[float(cluster[:,0].min()),float(cluster[:,1].min()),float(cluster[:,0].max()),float(cluster[:,1].max())] if len(cluster) else None
boundary_review=dict(snapshot=str(snapshots[-1]),frame='odom',
    lidar_return_cluster_bbox_xyxy_m=cluster_bounds,lidar_return_cluster_points=int(len(cluster)),
    planned_left_bay_crossing=[[.45,1.70],[1.60,1.70]],
    object_identity='unconfirmed; return cluster visually aligns with a furniture or lectern edge',
    intersects_planned_route=bool(cluster_bounds and cluster_bounds[0]<=1.60 and cluster_bounds[2]>=.45 and cluster_bounds[1]<=1.70<=cluster_bounds[3]),
    decision='do_not_run_original_left_bay_crossing',boundary_binding_verified=False)
b.save(r/'boundary_scan_review.json',boundary_review)
meta.update(mapping_status='partial_static_mapping_candidate',completed_at=time.time(),observation_points_deferred=True,
            boundary_binding_verified=False,movement_started=False,static_check_passed=False,
            map_reload_verified=True,shutdown_verified=True,route_completed=False,
            limitation='Static startup snapshot only. Mobile U-shaped classroom coverage not collected because stationary link freshness/continuity gate failed. No perimeter bound to odom; no aisle-exclusion polygon claimed.')
b.save(r/'manifest.json',meta)
b.save(mp/'classroom_candidate.json',dict(site='classroom_lectern_front',map_id=mapmeta['map_id'],status='partial_static_candidate',
    static_snapshot_only=True,allowed_polygon=None,polygon_frame='odom',boundary_binding_verified=False,
    observation_points_deferred=True,full_u_area_coverage=False,reload_verified=True,shutdown_verified=True,
    known_cells=mapmeta['counts']['known'],unknown_cells=mapmeta['counts']['unknown'],resolution=mapmeta['resolution']))
report=f'''# 教室讲台周围建图记录

日期：2026-11-17  
会话：`{meta['session_id']}`  
地图 ID：`{mapmeta['map_id']}`

本次按用户确认将小车放在讲台前横向通道左端附近，车头朝教室右侧。只进行了起点静态传感器采集与 SLAM 初始栅格保存，没有发送运动指令，没有登记观察点，也没有覆盖实验室既有地图。

共记录 {len(checks)} 个 60 秒静止检查窗口：其中 {len(data_checks)} 个收到话题数据但都未通过既定门限，另有 {len(checks)-len(data_checks)} 个窗口因桥接异常没有数据（该重复变换已清理）。有数据的窗口中，雷达最大帧间隔峰值为 {max(scan_gaps):.2f} 秒、深度点云峰值为 {max(depth_gaps):.2f} 秒，均高于 0.5 秒门限。因此没有使能底盘或沿讲台横向通道、左右区域行驶。起点扫描在 `odom` 约 x=0.81–1.49 m、y=0.40–2.02 m 处形成未识别返波簇，与原计划左侧横穿段重叠；物体身份尚未确认，原路线不执行。当前记录是部分静态候选图，不是红色 U 形区域的完整地图；本次未完成座位巷道禁入边界与 `odom` 的现场绑定。

候选栅格为 {mapmeta['width']}×{mapmeta['height']}、分辨率 {mapmeta['resolution']:.3f} m；已知格 {mapmeta['counts']['known']}（自由 {mapmeta['counts']['free']}、占用 {mapmeta['counts']['occupied']}），未知格 {mapmeta['counts']['unknown']}。地图已在隔离 ROS 域重新加载，分类占用值、尺寸和原点均匹配（0 个不匹配格）。保存有 PGM、YAML、原始栅格及 SLAM 位姿图。

停车核验：门控未使能；最后监控记录中的底盘线速度与四轮指令均为零，相关控制、SLAM 和原厂服务进程已退出。`start_app_node.service` 处于 inactive（enable 状态未修改）。跨会话定位、观察点及导航均未测试。

地图预览：`{pathlib.Path(mapmeta['raw_map_yaml']).parent.name}/classroom_static_candidate.png`。
'''
(r/'建图结果.md').write_text(report)
print(json.dumps(dict(session=str(r),map=str(mp/'map.yaml'),preview=str(mp/'classroom_static_candidate.png'),reload=True,shutdown=shutdown['passed'],status=meta['mapping_status'])))
