# TRACE 实车展示页

在 Windows 双击项目根目录的 `Open-TRACE-Dashboard.cmd`。它会启动或复用本地展示服务，并在默认浏览器打开 [展示页](http://localhost:8765/)。重启电脑或停止 WSL 后，再双击一次即可。也可以在 PowerShell 前台启动：

```powershell
wsl -d TRACE-Humble -- bash '/mnt/e/robot engineer/TRACE/offboard/dashboard/run.sh'
```

网页订阅电脑端 ROS 域 48 的 JPEG、`/map`、`/clock`、`map → base_footprint` 和停车状态。相机和定位需要已有车端及电脑端 ROS 数据链路。前台启动的网页服务可用 Ctrl+C 退出。

## 记忆与地图

页面从 `offboard/data/trace_dashboard.sqlite3` 读取最近确认。一次新图确认和对应任务结果在同一次事务中保存，旧事件继续保留。经过复核的真实确认也可按团队 `observation_result.schema.json` 导入。`target_id` 支持 `red`、`green`、`blue` 及团队样例使用的 `_target` 后缀。记录应提供区域、带时区的拍摄时间和照片。相对照片路径从记录文件所在目录解析。

```powershell
wsl -d TRACE-Humble -- python3 -B '/mnt/e/robot engineer/TRACE/offboard/dashboard/import_observation.py' '/path/to/confirmed_observation.json'
```

`--layout` 接收 JSON 文件，用经过核对的实时栅格指纹关联地图版本。先用 `/api/telemetry` 取得 `map.revision`，与实际加载的地图文件和点位登记核对后填写 `grid_revision` 和 `map_version`。可选 `map_regions` 以区域 ID 为键，属性 `center` 为地图坐标中的 `[x,y]`，`polygon` 为区域顶点数组，单位为米。相同地图版本的记忆可叠加区域和对应观察位姿。地图版本不同的记录通过卡片查看。

## 现场彩块搜索

实车验收后，在布局文件补充以下字段，然后用 `run.sh --layout /path/to/layout.json --onsite-search` 启动。启动此模式表示演示操作员已按项目约定确认现场并在场看护。

- `session_id` 对应活动会话的 ID。
- `envelope_m` 是现场确认的单路段位移限制，范围为 0 至 4 米且大于零。
- `regions` 按主点默认访问顺序排列。每项含 `id`、`main` 和可选 `backup`。每个观察点含 `point_record` 和 `visibility_config` 两个文件路径，支持相对布局文件的路径。点位记录沿用现有 `observation_points` 格式，须有同地图、同会话的导航与到达视野验收。可见性配置使用现有冻结方案及其参考 RGB 和深度，参考文件的相对路径相对于可见性配置。
- 支持红块、绿块和蓝块。新地图版本首次搜索时，系统将红块和蓝块的初始记忆登记为 P3，将绿块的初始记忆登记为 P2。后续以该目标最近一次带照片的新图确认区域优先，再按布局中的主点顺序检查其余区域。只有有效新图确认会更新该目标的记忆。
- 搜索使用现有 Nav2 导航与停车链。启动前核查实时栅格、车姿、现场边界、停稳状态和本会话静止检查。默认任务上限沿用计划值 300 秒，可用 `--timeout` 在先导测试后设置。备用点计入同一上限。

离线回归测试在 WSL 的 `dashboard` 目录运行 `python3 -B -m unittest -v test_dashboard.py`。
