# 冻结策略运行指南

冻结标签为 `experts-freeze-20261127`。当前 Git 版本化发布配置、车型和回归证据。全尺寸原生轨迹、回放和训练批次保存在本机 `runs/`，退役试验保存在项目之外的本机备份。

## 下压浅坑

~~~powershell
python scripts/run_strategy.py --strategy shallow_press --case right_track --depth-m .03 --adaptive-speed --run-id press_03_001
python scripts/run_strategy.py --strategy shallow_press --case wide --depth-m .04 --length-m .60 --adaptive-speed --run-id press_short_001
~~~

`--adaptive-speed` 选择冻结配置。批量计划传入几何并省略手工速度。正式结果用 `expert_training.eligible` 逐条筛选。先验范围与当前六类锚点见[下压验收](SHALLOW_ADAPTIVE_EXPERT_20261126.md)。

## 抬轮深坑

~~~powershell
python scripts/run_strategy.py --strategy wheel_lift --case seed_repeat --manifest configs/wheel_lift/centered_payload_release.json --lift-scene scenarios/wheel_lift/right_nominal.json --run-id lift_001
python scripts/plan_wheel_lift_batch.py --plan-id lift_lhs128 --pairs 128 --seed 20261113
python -u scripts/collect_wheel_lift_batch.py --plan runs/_plans/lift_lhs128/plan.json --batch-id lift_batch_001 --local-only
~~~

任务级与原完整质量结果的定义见[抬轮验收](WHEEL_LIFT_MISSION.md)。使用 `--lift-scene` 控制当前验证的场景几何，接口见[采样说明](WHEEL_LIFT_DATA_COLLECTION.md)。

## 数据与回放

每轮的 `run_manifest.json` 记录输入，`result.json` 记录验收。原生数据通常为下压 1 ms、抬轮 5 ms。Git 的 20 ms 样本用于快速核验，详细冲击和接地分析使用原生记录。Visualizer 启动工具直接打开本机已有运行。

~~~powershell
python scripts/open_run_visualizer.py runs/shallow_press/wide/adaptive1126_r8_wide_verify_d01_v25
~~~

旧 `run_strategy --strategy auto` 保留名义已配置场景的历史路由。新批量作业显式选择专家和冻结配置，以便把选速、场景和验收一同写入清单。
