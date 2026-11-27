# 两种主动悬架专家策略架构

项目以 `scripts/run_strategy.py` 作为单轮入口，`scripts/run_expert_batch.py` 作为混合批量入口。每轮求解在独立进程中运行，场景、输入和输出归属同一唯一编号。

| 目录 | 职责 |
| --- | --- |
| `src/ddevsim/strategies/wheel_lift/`、`src/ddevsim/static_wheel_lift/` | 抬轮控制、接近与停车、左右镜像、稳定性和任务验收 |
| `src/ddevsim/strategies/shallow_press/` | 坑形自适应速度、逐轮状态、悬架和四轮转矩、试验筛查 |
| `src/ddevsim/runtime/` | 公共 SI 接口、延迟加载注册、批量计划与运行清单 |
| `src/ddevsim/scenarios/`、`scenarios/` | 场景几何、初始化、物理路面和显示网格 |
| `src/ddevsim/vehicle_profiles/`、`evidence/static_fr_ii/model/` | 基础车型、场景隔离与版本身份 |
| `src/ddevsim/demonstration/`、`src/ddevsim/dynamics_data/` | 车载示范、动态状态和动作采集 |
| `src/ddevsim/native_video.py` | 原生历史定位、显示暂存和 Visualizer 回放 |

两个策略不互相导入。运行时和场景层提供中性接口。策略状态归属于各自的实例。输入观测采用 SI 量，四轮顺序为 FL、FR、RL、RR。输出是四轮转矩 N·m、四角主动悬架附加力 N、方向盘角 rad。记录原始单位及转换依据。场景模板的 length_m 是纵向长度，width_m 是横向宽度。单侧浅坑覆盖右侧轮迹，宽坑覆盖左右轮迹。

两者共用调参 I_I 的基础车身。抬轮镜像发布基线使用居中配载，下压使用已采纳的 MF52/3114 研究轮胎。基础车型源、辨识增益和抬轮控制参考放在 `evidence/static_fr_ii/`。这些文件是运行输入。核验时以实际生成模型、源数据与清单哈希为准。

下压的冻结入口是 `--adaptive-speed`。控制器依据已知坑形为一次通过选定一个参考速度。保留旧固定速度和分阶段接口供兼容调用，其中底层状态机、控制模块和测试也供当前算法使用。浅坑 `SIMULATION_PASS` 表示在本仿真模型通过研究筛查，`expert_training.eligible` 还检查车型、执行器、行程与假定净空。

抬轮任务级结果检查目标轮抬起越坑且任何轮未掉坑。原完整质量验收独立记录，训练采集同时检查两项。冻结版使用现有接口和判据。运行产物的目录与命令见[运行指南](STRATEGY_DEVELOPMENT.md)。
