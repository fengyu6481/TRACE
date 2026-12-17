# TRACE 六点采样基线 · 2026-11-30

本版本用于实验室同一场地的六点 RGB-D 采样。路线为 P3A → P3B → P1A → P1B → P2A → P2B。定位用两种量程的固定结构支持建立当前地图锚点。到点先完成位置阶段，再按需执行一次 Nav2 `Spin`，停车后保存 RGB-D 帧。该流程作为后续六点复采的默认入口。

## 运行入口

沿用现有活动会话与原来的车端、电脑端启动流程。实测联通采用车端 ROS 域 49 和电脑端 ROS 域 48，两端均设置 `ROS_LOCALHOST_ONLY=1`，通过现有 SSH 隧道跨设备传输。车端 ROS 2 接管时原厂 ROS 1 硬件服务处于停止状态。启程沿用当次现场看护约定，按现有停车和任务终止路径处理。

电脑端链路已经运行时，从 PowerShell 发起新任务：

```powershell
wsl -d TRACE-Humble -u root -- env ROS_LOCALHOST_ONLY=1 bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run_aux.sh' sample_four_points --supervised --six-points --global-start
```

车端 TRACE 已在运行、电脑链路需要重启时，使用仓库内同一个入口：

```powershell
wsl -d TRACE-Humble -u root -- env ROS_LOCALHOST_ONLY=1 bash '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/run_aux.sh' link_restart --reuse-robot
```

两端均需冷启动时，可在 WSL Bash 中通过原有 `link_restart` 传入车端回环设置。本轮现场是先启车端，再以 `--reuse-robot` 重启电脑链路。

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=48 ROS_LOCALHOST_ONLY=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH=/home/ubuntu/ros2_ws/src/trace/trace_autonomy:$PYTHONPATH
cd '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115'
python3 - <<'PY'
import baseline
import link_restart

baseline.REMOTE_ENV += 'export ROS_LOCALHOST_ONLY=1; '
raise SystemExit(link_restart.main())
PY
```

同一场景、同一会话内续跑本轮已停止任务时，用 `--resume <本轮 mission.json 的 WSL 路径>` 代替 `--global-start`，保留已采样站点。继续采用现有运行顺序。按董卓的要求，新增代码保持正常路径直接，校验集中在外部输入边界，异常保留原因。新的启动检查、运行检测、安全验证和测试模式只有在另有明确任务时才纳入。

## 归档内容

- `windows-sampling.tar.gz` 保存 Windows 工作区中的采样入口、导航、定位、行为树、停车取图、终端控制器源码、地图、点位、会话配置及任务证据索引。以 `TRACE/offboard` 为归档路径前缀的还原位置。
- `wsl-runtime.tar.gz` 保存实际 WSL TRACE 源码、Nav2 配置、隧道、录包程序和当前工作空间的安装产物。归档相对路径对应 WSL 的 `/home/ubuntu/ros2_ws`。ROS Humble 与 Python 系统包版本见 `wsl-packages.txt`。
- `jetauto-runtime.tar.gz` 保存 ROS 2 容器上的 TRACE 源码、导航区域配置、监控脚本、相关厂商底盘、车体、激光及相机文件。相对路径 `src/` 与 `install/` 对应车端容器工作空间，`home/ubuntu/` 对应容器原绝对位置。保留 TAR 中的符号链接。
- 代码快照针对当前 JetAuto 和 WSL 环境。系统 ROS 安装、设备权限和 SSH 登录仍由现有环境提供。
- Windows 快照包含本轮收尾时调整的使能重试等待。等待期间继续收取里程计回调。此处调整已过语法检查，六点实车记录来自调整前的运行。

## 2026-11-30 场地反馈

董卓查看代表图后反馈，P3A、P3B、P1A、P1B 和 P2A 基本过关，**P2B 定位精度仍待改进**。P2B 保存 6 对 RGB-D 帧。导航记录的停车位置残差约 12.5 cm，航向残差约 2.7°，来源是系统位姿估计。该点扫描复核未通过，现场反馈与残差应并列保存。

本轮共保存 48 对帧。任务最终停车已核实。P2 禁区原始审计因轨迹回调缺口中断，后用同次独立录包补证，估计最小净空 0.3198 m，按本轮 0.22 m 配置通过。六点可见性分类待做。

- [任务记录](../../data/nav_baseline_1115/20261125_103215_laboratory_observation/sampling_missions/20261130_111727_c97ce76b/mission.json)
- [P2B 到点记录](../../data/nav_baseline_1115/20261125_103215_laboratory_observation/goal_115631_six_20261130_111727_c97ce76b_r7c128f_P2B_1/result.json)
