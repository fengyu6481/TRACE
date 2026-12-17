"""Register the verified mapping artifact and preserve the actual stop evidence."""
import json,pathlib,shutil,time
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent
reload=json.loads((mp/'reload_verification.json').read_text());mapmeta=json.loads((mp/'manifest.json').read_text())
if not reload.get('passed'):raise RuntimeError('map reload is unverified')
state=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
processes=b.remote('ps -eo pid,args;')
remaining=[line for line in processes.splitlines() if any(s in line for s in ('lib/trace_autonomy/velocity_gate','lib/ros_robot_controller/ros_robot_controller','trace_autonomy/robot_offboard.launch.py'))]
last=state['last'];motors=last['/ros_robot_controller/set_motor']['motor_rps'];gate=last['/trace/gate_state']
stopproof=dict(verified_at=time.time(),last_monitor_stamp=state['stamp'],last_gate=gate,
    last_motor_commands=motors,remaining_control_processes=remaining,
    last_monitor_is_pre_shutdown=True,motor_commands_are_not_encoder_measurements=True)
stopproof['passed']=not gate['armed'] and all(abs(x[1])<1e-6 for x in motors) and not remaining
b.save(r/'shutdown_verified.json',stopproof)
if not stopproof['passed']:raise RuntimeError('shutdown evidence incomplete')
previous=b.BASE.parent/'current_map.json'
if previous.exists():shutil.copy2(previous,r/'previous_current_map.json')
pointer=dict(map_id=mapmeta['map_id'],map_yaml=mapmeta['raw_map_yaml'],raw_map_yaml=mapmeta['raw_map_yaml'],
    final_pose=mapmeta['final_pose'],map_frame='map',region=json.loads((r/'region.json').read_text()),
    exploration_status='bounded_supervised_mapping_route_complete',mapping_mode='supervised_mobile_lidar_slam',
    navigation_relocalization_validated=False,coordinate_quality='scan_matched; independent metric calibration pending',
    manifest=str(mp/'manifest.json'),reload_verification=str(mp/'reload_verification.json'),
    posegraph=str(mp/'posegraph'),registered_at=time.time())
b.save(previous,pointer)
motions=[json.loads(p.read_text()) for p in r.glob('motion_*_rectangle.json')]
successful=[m for m in motions if m.get('success')]
meta.update(mapping_status='local_mobile_mapping_complete',mapping_final_pose=mapmeta['final_pose'],
    map_reload_verified=True,shutdown_verified=True,completed_at=time.time(),
    completed_mapping_route=bool(successful),observation_points_deferred=True,navigation_relocalization_validated=False)
b.save(r/'manifest.json',meta)
report='''# 2026-11-16 小范围移动建图结果

本轮已完成现场看护下的小范围移动建图。当前车姿作为新起点，与此前 A 点无绑定。用户确认允许范围：当前起点前方 2 m、后方 0.5 m、左右各 1 m；车体保守半径 0.30 m。

最终地图：`map_161019/map.yaml`、`map_161019/map.pgm`；分辨率 0.05 m，167×178 格。地图显示的是雷达实际可见空间，蓝色允许运动范围仅为预览标注，没有写入占据栅格。

最终完整采集段完成了前进、侧向推进、转向和回程，记录于 `motion_161624_rectangle.json` 等实际 motion 文件（以本目录文件为准）。这是现场看护下的程序控制建图路线，不是全场自主探索或导航复访验收。最终停车位置为系统估计，未经现场独立测量。

已修复两处实际阻塞：扫描参照更新过晚且更新条件与有效匹配条件不一致，转向后逐渐丢失重叠；导出 YAML 默认 free_thresh=0.25 会把 PGM 灰色205未知像素在重新加载时变为自由空间。参照更新修复先用实测扫描回放验证，再继续实车采集；栅格导出采用 free_thresh=0.196 并保存精确原点，未手工清除未知或障碍。

验证：真实 Nav2 map_server 在隔离 ROS 域45重新加载；29,726 格全部一致、原点一致。位姿图序列化服务成功，posegraph.data 和 posegraph.posegraph 均保存。未执行 AMCL 重定位、观察点登记、找物或巡查。

电脑上的建图、定位、深度处理和证据采集沿用 WSL TRACE-Humble；车端负责采集和门控执行。结束时 gate 未使能、最后四轮指令为零，实际车端控制进程已退出，详见 shutdown_verified.json。四轮指令不等同编码器实测速度。

本轮入口在 Windows `TRACE/offboard/nav_baseline_1115/mapping_session.py`，通过 run_aux.sh mapping_session 调用。prepare/start 创建并启动新的当前起点会话；drive --route rectangle 执行建图路线；save 保存栅格与位姿图；stop 停止本轮程序。真实动作仅在当次用户确认范围和现场看护后执行，不将本轮确认自动复用于未来场地。

下一次若小车被搬动或断电，不直接复用旧里程计坐标；先加载这张地图并重定位。观察点尚未登记，按用户要求留待建图后处理。
'''
report=report.replace('`motion_161624_rectangle.json` 等实际 motion 文件（以本目录文件为准）','`'+next(p.name for p in sorted(r.glob('motion_*_rectangle.json'),reverse=True) if json.loads(p.read_text()).get('success'))+'`')
(r/'建图结果.md').write_text(report)
print(json.dumps(dict(session=str(r),map_id=mapmeta['map_id'],reload_verified=True,shutdown_verified=True,route_completed=bool(successful))),flush=True)
