# 2026-11-15 基础导航实测入口

## 四点 RGB-D 采样

现场确认四站通道已清空并有人看护后，使用 `link_restart` 启动传感器与桥接链路，再执行四点采样任务。任务从实时激光定位开始，按照 P1A → P1B → P2A → P2B 顺序到点并停车采样。

```powershell
wsl -d TRACE-Humble -u root -- bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run_aux.sh' link_restart
wsl -d TRACE-Humble -u root -- bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run_aux.sh' sample_four_points --supervised
```

活动会话的 `sampling_missions/<任务 ID>/mission.json` 记录站点顺序、导航结果、实车轨迹、采样路径和终止原因。采样窗口内至少保存五对合格 RGB-D 帧，视野标注以采到的图像复核为准。

## 六点 RGB-D 采样

2026-11-30 实测基线作为后续默认入口。完整命令、三端代码及配置快照和点位反馈见 [六点采样基线](../baselines/2026-11-30_six_point_sampling/README.md)。

现场确认路线畅通并有人看护后，在链路就绪的情况下执行以下命令。任务按 **P3A → P3B → P1A → P1B → P2A → P2B** 到点采样。启动时根据当前地图绑定 P3 点位，将 P3 禁区加入代价地图，结果写入独立的 `mission.json`。

```powershell
wsl -d TRACE-Humble -u root -- bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run_aux.sh' sample_four_points --supervised --six-points
```

当小车当前位置未知或在上次任务后被移动时，给新任务加 `--global-start`，先通过全局扫描定位再开始六点路线。该选项与 `--resume` 互斥；恢复任务仍从当前会话的实时位姿继续。

有可移动遮挡物时，全局定位可用 4 m 和 8 m 扫描中多帧、多方向的地图结构交叉确认当前位姿，遮挡物位置无需预先输入。任务的扫描证明会记录各距离范围的匹配比例和方向覆盖。

采样到点先用 Nav2 完成位置阶段，再按实时航向差执行一次 `Spin`。取图前检查停车后的目标位置和航向，任务日志保存两阶段动作结果。

```powershell
wsl -d TRACE-Humble -u root -- bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run_aux.sh' sample_four_points --supervised --six-points --global-start
```

2026-11-19 实验室 3×4 m 入口：`run_aux.sh lab_mapping prepare --max-range 4`、`start`、`check`、`snapshot`、`probe`、`accept_probe --distance <现场确认米数>`、`drive`、`save`、`stop`。新场地起点须现场确认，+x为初始前方、+y为初始左方；旧教室与旧矩形路线不可直接复用。`resume`仅用于显式授权、故障后静止复查及扫描地图一致性通过的本次剩余返程，最多180秒，保留原故障及原600秒预算结果。定位截断范围不影响完整激光防撞或8米SLAM建图。原始记录器单段最大600秒，启程前必须验证实际进程和数据；最终图经`verify_mapping_reload`与静止扫描检查后由`finalize_lab_mapping`登记，独立标定和跨会话重定位仍单列未验收。

2026-11-16 已完成一次现场看护下的小范围移动建图，记录在 `../data/nav_baseline_1115/20261116_155644_mobile_mapping/建图结果.md`。最终地图 `map_161019/map.yaml` 已通过真实 map_server 隔离重载，未知格和原点均保持一致；`../data/current_map.json` 已登记这张地图。建图入口为 `run_aux.sh mapping_session`，使用当次确认的当前车姿和范围；不能将当前车姿自动当成此前 A 点。尚未进行这张地图的 AMCL 重定位或观察点复访验收。

实际源码：WSL TRACE-Humble `/home/ubuntu/ros2_ws/src/trace`；车端容器 `/home/ubuntu/ros2_ws/src/trace`。Windows 旧 `src/computer_runtime` 不作为运行源。

当前证据根目录：`E:\robot engineer\TRACE\offboard\data\nav_baseline_1115`，`active_session.txt` 指向当次会话。电脑 ROS 域 48、车端域 49；通过两条 SSH TCP 转发通道通信。

Windows PowerShell 命令：

```powershell
# 仅启动本阶段硬件、通信、时钟、点到线定位、RGB-D 和深度障碍处理；永不自动使能。
wsl -d TRACE-Humble -- bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run.sh' start
# 从上次转向中断处恢复：载入已回放检查点和同一地图；不把当前位置当成 A。
wsl -d TRACE-Humble -- bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run.sh' resume
# 加载当次保存的参考地图、AMCL 和 Nav2，仍不使能。
wsl -d TRACE-Humble -- bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run.sh' localize
# 完整负载静止检查，60 秒，有界等待并保存结果。
wsl -d TRACE-Humble -- bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run.sh' check --seconds 60
# 立即取消目标并请求解除使能；保留传感器与日志。
wsl -d TRACE-Humble -- bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run.sh' disarm
# 取消目标、解除使能后，仅关闭本轮登记的进程组。
wsl -d TRACE-Humble -- bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run.sh' stop
```

运动入口 `run_nav.sh` 每次只发送一个有时限的 Nav2 目标。先在未使能状态等待本目标的新鲜、经过碰撞检查的速度请求，才显式使能；结束、取消、超时或异常均请求取消与停车。运动前必须核对参考地图、现场允许区域、现场看护、传感器/TF、原始记录和停车链。不要在无人看护时运行运动入口。

`resume` 只适用于人工搬动后大致回到已记录的中断位置：它保留旧地图与里程计坐标，以 AMCL 扫描匹配重新定位；新会话的 `physical_A_binding_valid` 保持为 false。定位、地图匹配和完整负载静止检查未通过前，运动入口拒绝执行。

2026-11-16 恢复检查新增：`start` 必须确认原厂 `start_app_node.service` 为 inactive，并实际收到雷达、IMU、电池和 RGB-D 数据；仅 TCP/时钟连接不算传感器启动成功。重启后原厂服务可能再次启动；本轮只停止它，不改变开机启用设置。

当前 WSL 到热点的直接网络曾超时，Windows 原生 SSH 当时仍可用；SSH 使用 Windows 入口转送并保留原车端密钥验证。长连接必须保留运行终端；通信恢复后无自动使能。两端桥新增 2 秒无接收关闭旧 TCP 的重连机制；原 0.5 秒失联停车、0.3 秒速度看门狗不变。

本轮 `recover_scan_pose.py` 是离线当前扫描恢复诊断，`apply_scan_recovery.py` 只在未使能、四轮指令归零时应用扫描求出的位姿初值。扫描匹配、同会话 60 秒完整负载静止检查以及当前地图检查都通过后才可运动；恢复初值不等于现场独立验收。

本轮 A/B 距离由用户实测为 1.14 m。允许区域以原 A 与朝向为基准：前4 m、后0.5 m、左4 m、右1 m。用户现场测得含突出件的整车长30 cm、宽26 cm；继续使用保守半径0.30 m。18:52 新会话的用户确认布置包含 A 前方约2.2 m、左侧约1 m 的两处固定参照面，并重新在 A 对齐；这些是名义布置位置，未经独立坐标测量。

软件速度上限：线速度0.06 m/s、角速度0.18 rad/s；当前控制器的转向请求为0.10 rad/s。命令/驱动看门狗0.3 s，激光/定位/深度新鲜度门限0.5 s。未增加软件低电禁行，硬件保护保持原样。

车端 `robot_monitor.py` 只记录：门控、驱动速度、发给电机板的四轮速度、激光年龄、IMU、电压、温度和负载，不发布控制。四轮指令归零和服务成功回执需要现场停稳确认；电机指令不是编码器实测速度。

原厂 `start_app_node.service` 已因本轮 ROS 2 接管停止，未自动恢复，也未更改其开机启用配置。重启设备后须再次核查，不能让原厂 ROS 1 与本轮 ROS 2 同时占用设备。

已有源码备份、原始失败记录、隔离回放、静止检查、新旧参考地图及其摘要均保存在会话目录。首张单帧地图保留在 `map`；多帧静止辅助参考地图另存版本目录。辅助静止建图不代表自主建图通过。

当前导航的系统判定和用户独立测量分开记录。`result.json` 内 `passed` 是系统动作/估计误差判定；独立测量为空时，不能将其扩大解释为该项现场验收完成。

最新候选定位范围：点到线定位和 AMCL 只使用 3 m 内实测轮廓；参考栅格仍用 8 m 原始扫描建立，以保留 A/B 通路上的射线自由空间。完整激光仍进入碰撞监测与原始记录。检查同时保存 `scan_map_distance`（明确为 3 m 定位范围）与 `scan_map_distance_raw_full`；不得将前者解释成整张地图匹配通过。3 m 截断建图曾导致 A 紧贴地图边缘，失败候选地图保留，不虚构自由区域补洞。

运动入口要求当前地图有最近 180 s 的完整 60 s 静止通过记录；使能前写入 `motion_arm_attempted`。存在该标记时，`start` 拒绝重设里程计原点；必须明确重新在 A 对齐并创建新会话，或另行实现并验证地图重定位。`start` 不是任意位置的恢复定位命令。
