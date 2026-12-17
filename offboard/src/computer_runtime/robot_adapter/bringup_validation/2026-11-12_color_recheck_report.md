# 三色物块复核与记忆更新

日期：2026-11-12，Asia/Shanghai。董卓。
本轮会话 recheck_20261112_203415；历史会话 search_20261112_192415。

## 本轮结论

三个颜色目标均获得晚于上一轮的真实图像，已追加版本化记忆更新，保留原始记录并更新 latest 指针。重新连接 SQLite 查询得到三项本轮更新，完整性和外键检查通过。

- 红块：新图显示位于另一侧双椅电脑桌前，靠近地垫和浅色地面的交界。多帧扫描和停车图支持场景位置发生改变。
- 蓝块：重新看见，位于机器人展示架前地垫。固定背景配准与上轮图像相符，不能证明精确物理位置毫无变化。
- 绿块：重新看见，与起始方向电脑桌前地垫的旧图位置一致。

位置是定性场景描述、照片和观察点编号，不是地图米制坐标。三个物体沿用上一轮 object_id，基于受控场景每种颜色仅一个块的假设；不声称泛化实例识别。

## 路线与效率

无需平移：左转连续扫描 19 秒（0.18 rad/s）→ 左转扫描 16 秒（0.18 rad/s）→ 右转 5.2 秒（0.18 rad/s）对准新红块位置停车拍照。

三段日志实际转动时间合计 40.29475 秒，平移指令距离为 0。它不是总任务耗时：起点图片至最终停车约 261.3 秒，另有图片传输、后台配准、数据库处理与报告时间。相较上一轮 14 段，本轮为 3 段，减少了启动、传图和人工判读等待；不能把约 40 秒写成完整任务耗时。

55 张原始采集图（含运动帧和停车帧）、165 条逐帧颜色状态、3 条记忆更新。各色完整颜色证据帧数：蓝 6、绿 8、红 14；这些帧不是独立试验次数。

## 新证据与对照

| 颜色 | 本轮主证据 | 状态 |
|---|---|---|
| 绿 | start.jpg | 新鲜完整颜色证据；原场景位置一致 |
| 蓝 | sweep_left/sweep_018.jpg | 新鲜完整颜色证据；运动中拍摄，扫描多帧重复看见 |
| 红 | red_new_view/observation.jpg | 新鲜完整颜色证据；新场景位置，后续三张停车图继续复核 |

绿块上轮 final_00 与本轮 start，用固定背景特征配准得到 69 个内点，预测目标中心与新检测中心残差约 0.39 像素。蓝块上轮 blue_approach01 与本轮 sweep_018 背景配准得到 147 个内点，残差约 5.07 像素。这只是图像与场景位置一致性证据，不是标定的世界坐标或误差范围。

红块历史图背景是窗边、黑色设备箱及桌椅，新红块停车图背景为另一侧双椅电脑桌和地面交界。本轮扫描覆盖了原红块方向，但不能仅根据原处未检出就当作负证据。红块变化判断基于新位置重复观测及场景参照，未获得精确位移距离。

未重启 SLAM，未校准相机与底盘 TF；没有可用于比较的物体地图坐标，也没有自动导航复访原精确观察点。物体 map_coordinates 保持 null。

## 停车和现场

初始电压 11.586V，最终 11.533V；三段均 pulse_budget_complete、controller_zero_state_confirmed=true，未记录其他非零指令。保留 10V 低电量、激光时效、转向可见点扫掠余量与独立看门狗。后方激光盲区仍依赖用户明确持续现场看护。

最终额外发布 40 次零速度，控制器三轴速度为 0。用户回复“完全停住，全程无碰撞”。red_new_view 的 ROS 订阅线程在已停车保存结果后出现关闭异常，进程返回 0；此限制保留，不声称软件完全无异常。

## 数据和代码

电脑证据：E:/robot engineer/TRACE/data/openfloor/recheck_20261112_203415/。
小车原始证据：/home/jetauto/trace_validation/data/recheck_20261112_203415/。
数据库：E:/robot engineer/TRACE/data/trace_events.sqlite3。
新增表 color_recheck_sessions、color_recheck_frames、color_recheck_evidence、color_memory_updates、color_memory_latest、color_recheck_queries，未修改上一轮 color_search_memory。

memory/ingest_color_recheck.py 仅离线入库、图像判读与回读，无运动命令。本轮判读的观察点选择、定性位置描述和“红色位置变化”属于助手结合真实图像的场景复核，不是自动变化识别算法的测试结果。

recheck_result.json 为最终结果，updated_memory_query.json 为独立连接回读，all_color_evidence.json 为逐帧检测，operator_confirmation.json 为现场回复。background_comparison.json 和 red_background_candidates.json 保留图像配准证据及限制。

下一次实际找物应读取 color_memory_latest 并继续取得新图复核；旧位置保留历史，不再默认作当前位置。

