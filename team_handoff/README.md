# TRACE 离线协作包

本包供聂荣上、杨恩胜在无法进入实验室、无法连接 JetAuto 的情况下开展开发。现场机器人只由董卓连接、启动、运行和停车。队友不需要尝试 SSH、操作底盘或启动任何实车脚本。

## 包内文件

- `TEAM_WORKFLOW.md` 说明整体协作步骤、现场与离线工作的边界、交付及集成方式。
- `TASK_NIE_VISION.md` 是视觉检测与可见性判断任务卡。
- `TASK_YANG_MEMORY.md` 是事件记忆与实验记录任务卡。
- `contracts/observation_result.schema.json` 定义离线观察结果接口。
- `templates/dataset_manifest.csv` 用于记录照片及人工标签。
- `fixtures/mock_observations.json` 提供模拟观察数据，便于在真实照片到齐前开始编码。
- `fixtures/images/` 和 `fixtures/generate_mock_images.py` 提供可重复生成的合成图片，只用于打通离线程序。
- `references/` 收录少量现有代码参考。它们是历史原型，不能视为当前红色目标完整能力或导航验收结果。

## 当前材料边界

模拟样例不是实车数据。真实照片、地图 ID、点位坐标、导航结果和运行时间，须等董卓在现场采集后再加入共享数据包。所有实验结论以实际运行日志和可核对证据为准。

