# DDEV TruckSim 专家策略平台

**R7 正式采集**　[两路求解、后台上传与断点恢复](docs/R7_STREAM.md)。2,048 轮计划已启动。运行中请用下方只读看板，避免重复启动。

**R7 八轮预实验**　[双专家 8/8 与服务器 M7 复核](docs/R7_CAMPAIGN.md) · [逐轮证据](evidence/r7_review02.json)。五文件交付包含 E1 前 2 kHz 请求、首步与实际动作。

**R7 单轮审核**　[场景初始化与看板](docs/R7_CAMPAIGN.md) · [样例回执与字段形状](evidence/r7_review01.json)。终端可使用 `python -u scripts/run_r7_campaign.py --watch` 只读查看进度。

**R7 双专家 2,048 轮采集**　[启动、续传和数据字典](docs/R7_CAMPAIGN.md) · [逐轮计划](evidence/r7_2048_plan.csv)。两期各 1,024 轮，默认命令只预检，显式加入 `--execute` 才执行。

**R7 采样前验证**　[交接范围、轮胎敏感性、分批上传与日志归档](docs/R7_SAMPLING.md) · [原生结果与服务器回读](evidence/r7_sampling.json)。单轮迹 1–9 cm 浅坑，10–40 cm 抬轮。

**R6 浅坑专家出坑修正**　[64 组复核与额外 2 组边界](docs/R6_HOLD64.md) · [结果图](evidence/r6_hold64.png) · [原始与复测指标](evidence/r6_hold64.json)。原设计首次通过 63/64，分轴修正并复测后 64/64，额外边界 2/2。

**R6 浅坑定速与主动减振**　[同速被动悬架对照、深坑速度波动与 10 组随机验证](docs/SHALLOW_COMFORT_R6.md) · [对照图](evidence/shallow_comfort_r6.png) · [逐轮数据](evidence/shallow_comfort_r6.json)。沿用 R5 统一仿真基线。

**浅坑指定速度保持**　新增 `--hold-speed-kph`，保留 R5 自动选速。见[运行方法、车速误差与悬架减振对照](docs/SHALLOW_SPEED_HOLD.md)和[原生曲线](evidence/shallow_speed_hold.png)。

**R5 冻结基线**　`experts-r5-frozen`（`dfb284e`）。独立随机回归深坑 8/8、浅坑 8/8，三份真实轨迹通过服务器隔离接收与读取。见[独立验证、浅坑速度及冲击指标、服务器路径](docs/R5_INDEPENDENT.md)和[逐轮数据](evidence/r5_independent.json)。未启动批量采集或训练。

**当前版本 R5**　[共用车辆、轮胎接触与原生复核](docs/SHARED_TANDEM_R5.md) · [逐轮证据](evidence/shared_tandem_r5.json)

居中抬轮与自适应下压 E1 现共用同一个 MF52/3114 双椭圆接触模块。已核对左右深坑提轮、4 cm 宽坑轮速和停车表现。复核命令见 [R5 报告](docs/SHARED_TANDEM_R5.md)。原 [R4 浅坑验证](docs/SHALLOW_TANDEM_R4.md) 与下表均为历史记录。

本项目使用 TruckSim 2019 和 Python。抬轮和下压专家独立维护算法、发布配置和验收，共享场景、求解器、批量入口与原生回放。

| 专家 | 冻结配置 | 验证记录 |
| --- | --- | --- |
| 抬轮 `wheel_lift` | [居中配载、MF52/3114、零常驻制动](configs/wheel_lift/centered_payload_release.json) | [64 轮随机复核与长坑修正](docs/WHEEL_LIFT_MF52.md) |
| 下压 `shallow_press` | [坑形自适应速度](configs/shallow_press/adaptive_speed_expert_20261126.json) | [6 个几何与同速对照](docs/SHALLOW_ADAPTIVE_EXPERT_20261126.md) |

## 单轮仿真

以下命令从项目根目录运行。每轮写入独立的 `runs/<strategy>/<case>/<run_id>/`，可在命令末尾添加 `--dry-run` 预检。仿真使用本机 TruckSim 求解器及其授权。

~~~powershell
python scripts/run_strategy.py --strategy wheel_lift --case seed_repeat --manifest configs/wheel_lift/centered_payload_release.json --lift-scene scenarios/wheel_lift/right_nominal.json --run-id lift_seed_001
python scripts/run_strategy.py --strategy shallow_press --case wide --depth-m .06 --length-m .8 --width-m 1.8 --adaptive-speed --run-id press_seed_001
python scripts/open_run_visualizer.py runs/shallow_press/wide/press_seed_001
~~~

抬轮可通过 `--lift-scene` 指定左右轮迹和整数厘米场景，见[抬轮采集说明](docs/WHEEL_LIFT_DATA_COLLECTION.md)。下压的 `--adaptive-speed` 使用坑形选定速度上限 25 km/h，按单侧或宽坑使用不同的校准曲线。车辆从静止起步，前后轴过坑保持同一速度参考。先用已通过的锚点，然后逐条筛选新工况。下压失败或越界点不得进入正样本。

## 批量仿真

将计划保存为 JSON。每轮用唯一的 `run_id`，`args` 传递该策略的单轮参数。

~~~json
{
  "version": 1,
  "runs": [
    {
      "strategy": "wheel_lift",
      "case": "seed_repeat",
      "run_id": "frozen_lift_001",
      "args": ["--manifest", "configs/wheel_lift/centered_payload_release.json",
               "--lift-scene", "scenarios/wheel_lift/right_nominal.json"]
    },
    {
      "strategy": "shallow_press",
      "case": "wide",
      "run_id": "frozen_press_001",
      "args": ["--depth-m", "0.06", "--adaptive-speed"]
    }
  ]
}
~~~

~~~powershell
python scripts/run_expert_batch.py --plan my_batch.json --batch-id freeze_batch_001 --dry-run
python scripts/run_expert_batch.py --plan my_batch.json --batch-id freeze_batch_001
~~~

批量结果在 `runs/_batches/<batch_id>/summary.json`。车载相机及状态、动作采集见[示范接口](docs/VLA_CAPTURE.md)。完整原生数据和 Visualizer 回放由 `runs/` 在本机管理。

## 验收数据与版本

Git 跟踪[下压验收证据](evidence/shallow_adaptive_expert_20261126/verified_matrix.json)、[同速被动对照](evidence/shallow_adaptive_expert_20261126/matched_passive_comparisons.json)、[抬轮验收证据](evidence/static_fr_ii/centered_release7_mission_audit.json)和 20 ms 响应样本。两个样本索引记录原生 CSV 的相对路径及 SHA‑256。清理后补跑了[两种专家的原生回归](evidence/freeze_verification_20261127.json)。车型、增益及控制参考也在 Git 中版本化。

冻结标签为 `experts-freeze-20261127`。旧研究可从清理前的 Git 历史或本机备份恢复。运行合同与保留的兼容入口见[架构](docs/ARCHITECTURE.md)和[运行指南](docs/STRATEGY_DEVELOPMENT.md)。

~~~powershell
$env:PYTHONPATH = 'src'
python -m pytest -q
git diff --check
~~~
