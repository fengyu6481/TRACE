import pathlib,json,subprocess,shlex
p=pathlib.Path('E:/robot engineer/TRACE/offboard/nav_baseline_1115');out=pathlib.Path((p/'last_repair_dir.txt').read_text())
backup='/mnt/e/robot engineer/TRACE/offboard/data/'+out.name+'/computer/trace_autonomy/trace_autonomy'
script="import importlib.util,pathlib,queue,threading,json; s=importlib.util.spec_from_file_location('before',"+repr(backup+'/offboard_bridge.py')+");m=importlib.util.module_from_spec(s);s.loader.exec_module(m);b=m.Bridge.__new__(m.Bridge);b.role='robot';b.rpc={};b.inbox=queue.SimpleQueue();b.latest_ros={};b.inbox_lock=threading.Lock();b.replaced_ros=0;[b.on_packet({'kind':'ros','key':'depth'},b'frame') for _ in range(10000)];print(json.dumps({'before_pending_sensor_samples':b.inbox.qsize(),'expected_bounded_by_topic':1}));assert b.inbox.qsize()>1"
env='source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; /usr/bin/python3 -'
r=subprocess.run(['wsl','-d','TRACE-Humble','--exec','bash','--noprofile','--norc','-c',env],input=script,text=True,capture_output=True,encoding='utf-8',errors='replace',timeout=20)
(out/'original_queue_reproduction.log').write_text(r.stdout+r.stderr,encoding='utf-8');assert r.returncode==0
report=json.loads((out/'report.json').read_text());report.update(computer_regressions=13,robot_regressions=7,geometry_regressions=12,robot_depth_encodings=['16UC1','32FC1'],computer_build='passed',robot_build='passed',full_ros2_sensor_chain_retested=False,factory_service='left active',motion_commands_sent=False)
(out/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
note='''# 2026-11-19 快速检查与修复

已连接 JetAuto 宿主机和 ROS 2 容器。硬件确认：Jetson Nano，4 核，约 4 GB 内存；初次检查可用内存约 1.8 GB，交换区使用为 0。当前原厂 ROS 1 服务 active，容器没有 TRACE 控制进程。

## 已实际修改与构建

- WSL 与车端 offboard_bridge.py：接收 ROS 数据按话题只保留最新待处理帧，防止积压旧帧；RPC 仍为 FIFO，响应直接唤醒等待者。原版重放 10000 帧后队列保留 10000 帧，修复后同一话题仅保留最新帧。
- WSL 与车端 offboard_bridge.py：保留 JSON 文件内分段时序样本，控制台不再每 2 秒打印整套大型数组；增加替换帧计数。
- 实际 WSL image_processing.py：移除重复嵌套的尺寸条件；健康报告每秒独立刷新，无 RGB 或匹配帧时也能显示深度状态；保留既有新鲜度阈值和原采集时间戳。
- optimize_depth_transport.py：原脚本可能反复追加第二套深度变换，改为只读验证入口，不再打补丁或重启节点。实际车端已核对仅有一个 depth_stride2，电脑接受原始与已降采样深度。
- 两端 colcon build --packages-select trace_autonomy --symlink-install 均通过。运行源码原件已备份在本目录 computer/robot 子目录，远端也有时间戳备份。

## 验证

WSL 13 项、车端桥接 7 项、边界几何 12 项全部通过；车端真实 ROS 序列化的 16UC1/32FC1 深度逐像素隔点比对通过。测试使用隔离 ROS 域与合成输入，不发布实车运动。

原厂现成驱动的 12 秒只读采样：雷达约 12.89 Hz，最大间隔 0.0883 s；深度约 29.43 Hz，最大间隔 0.0455 s；RGB 约 27.35 Hz，最大间隔 0.0452 s。该结果仅说明本次原厂驱动短窗口连续性，不能替代 TRACE ROS 2 全负载链路验收。

未停止或重启原厂服务，未启动 ROS 2 传感器、控制器、建图或运动，未修改历史地图/观察点，也未放宽停车阈值。后续仍需在现场确认后做 ROS 2 接管与完整静止传感器链路复测，再决定是否移动建图。
'''
(out/'检查与修复.md').write_text(note,encoding='utf-8')
print('REPORT',out)
print(r.stdout.strip())

