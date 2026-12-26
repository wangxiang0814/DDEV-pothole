# R7 双专家 2,048 轮采集

本机已生成 [逐轮排程快照](../evidence/r7_2048_plan.csv)。正式入口为 [run_r7_campaign.py](../scripts/run_r7_campaign.py)。计划与执行分离，未经 `--execute` 不启动求解或 SSH。旧的独立 LHS 计划不包含这里的跨专家配对和分组，勿混入本批。

## 在本机 PowerShell 运行

使用已能运行 TruckSim 原生求解器的 Python 环境与可用许可证。先在项目根目录查看预检信息。

```powershell
Set-Location -LiteralPath 'F:\1tongji\1 分布式电驱\Research\TruckSim仿真'
$env:PYTHONUTF8 = '1'
$env:OPENBLAS_NUM_THREADS = '1'
python -u scripts/run_r7_campaign.py
```

计划为 `runs/_plans/r7_2048/campaign.json`，对应的 `episodes.csv` 包含本地及远端 ID、几何、分组、期次、目标速度。不要删除本机计划目录或重新生成同名批次。默认种子为 20261226。新名称首次建表时会排除本机可读的历史几何，因此历史数据改变后，仅靠种子不保证重建同一排程。Git 快照用于校核。

确认后任选一种方式执行，推荐先跑第一期。

```powershell
# 第一、二期分开启动，每期 1,024 轮
python -u scripts/run_r7_campaign.py --wave 1 --execute --archive-logs
python -u scripts/run_r7_campaign.py --wave 2 --execute --archive-logs

# 或者连续执行两期
python -u scripts/run_r7_campaign.py --execute --archive-logs
```

每期先浅坑后深坑，各 512 轮。默认每 8 轮核验上传一次。浅坑用两个独立进程，深坑顺序执行。单许可证可加 `--workers 1`。每组开始前检查空间，保留 20 GB 余量，并按每个待运行工况预留 300 MB。空间不足时停止，不能由此推断整批一定装得下。保持终端打开，按轮查看工况、求解状态、合格数、SHA 回读进度及归档节省量。

- 中断后使用相同命令续跑，已记录合格的轨迹只复核，不重跑。网络错误默认再试 2 次，每次先查远端已有文件。原生命令中断留下的不完整目录不会被覆盖。异常工况留在本机，未通过不得计入有效数量。若一整组待运行工况均失败、摘要冲突、发生重复轨迹或代码和输入变更，程序会停止，先处理对应原因。不会静默换点。
- 如只补传第一期已有数据，运行 `python -u scripts/run_r7_campaign.py --wave 1 --sync-only --execute --archive-logs`。不启动求解器。缺少轮次返回非零。只在本机采集可用 `--execute --local-only`，此模式不能归档或补传。首次选择的目标路径及 SSH 别名需保持一致。
- 批次目录为 `runs/_batches/r7_2048_p1`、`l1`、`p2`、`l2`（均带 r7_2048_ 前缀）。每个目录的 training_batch.json 保存本地资格，delivery.json 保存上传回执。两期共用计划目录中的 trajectory_hashes.json。只有四份回执各 512 条通过回读，才算完成 2,048 条交付。
- 默认服务器为 SSH 别名 `ddev-pi`，目标根目录 `/home/ps/wangxiang/ddev-dynamics/datasets/raw`，下分 `shallow_press_tandem_3114_v1_e1_50hz_r7` 和 `wheel_lift_tandem_3114_v1_e1_50hz_r7`。用 `--ssh-host`、`--remote-root` 覆盖。服务器每轮的目录以 episodes.csv 内的 remote_episode_id 命名。
- 仅在显式使用 `--archive-logs` 且整组校验成功后才压缩白名单内的高频 CSV 和诊断日志。逐文件读取 ZIP 校验摘要，再释放未压缩副本。各分批计划首轮及 `--keep` 指定的本地完整 ID 保留原日志。需要时从 verified_logs.zip 还原。训练文件、执行器记录、车辆与场景文件、VS 回放均留在本地。

## 采样与数据分组

[设计代码](../scripts/r7_design.py) 在各实际深度层内使用两期分层拉丁超立方。分别平衡浅坑长度与速度四分位、深坑长度与起步距离分区，离散量化后在合法候选中优先选取最小点距较大的方案。受条件约束与取整影响不保证每一维连续均匀。单轮迹横向偏移为向外正，左右中心 ±(63 + 偏移) cm。宽坑偏移直接作为中心横坐标。详细边界见 [R7 范围](R7_SAMPLING.md)。

| 类型 | 总轮数 | 第一期 | 第二期 | 训练 | 验证 | 测试 |
|---|---:|---:|---:|---:|---:|---:|
| 浅坑左右各 352 | 704 | 352 | 352 | 528 | 88 | 88 |
| 浅坑宽坑 | 320 | 160 | 160 | 240 | 40 | 40 |
| 深坑左右各 512 | 1,024 | 512 | 512 | 768 | 128 | 128 |
| 合计 | 2,048 | 1,024 | 1,024 | 1,536 | 256 | 256 |

- 单轮迹 1–9 cm 每侧依次为 32、32、32、40、40、40、40、48、48 轮。宽坑 1–6 cm 各为 40、48、56、80、64、32 轮。
- 深坑每侧在 10、11 cm 分别为 48、24 轮，12–25 cm 每深度 12 轮，26–27 cm 每深度 32 轮，28–30 cm 每深度 16 轮，31–34 cm 每深度 20 轮，35–39 cm 每深度 12 轮，40 cm 为 20 轮。
- 9/10 cm 共 48 组对照，每组两个深度各跑左右两轮，共 192 轮。所有同组样本及其滑窗必须按 sampling.group_id 和 sampling.split 同进同出，服务器训练程序应直接使用 split，禁止按帧随机重分。分组字段用于管理与评价，不能作为控制器未来动作的输入。
- 除场景去重外，规划时避开同长度、同起步距离、相同抬轮增益平台或相同浅坑深度与速度的重复组合。执行时以原生前状态、40 步动作、后状态数组联合 SHA-256 跨两期检查。历史排除只覆盖本机可读历史，不能代替与所有远端旧数据的全量比对。

## 数据格式

服务器每轮原子落盘三份文件。training.json 由本地 training_batch_metadata.json 增加远端 ID、长度、摘要等字段生成。含 channels 的顺序、单位与 SI 比例，scenario、phase_events、任务与资格、sampling、actuator_trace 及来源。原始本地 training.json 保持不变。正式任务与诊断分离，不上传视频或整个 TruckSim 工作目录。

| training.npz 数组 | 每个 20 ms 区间的数据 |
|---|---|
| t0_s / t1_s | 仿真起止秒，前状态对应 t0，下一步目标对应 t1 |
| state_before_native / state_after_native | 各 133 个原生输出，含三向轮胎力、滑移、弹簧及阻尼力、外加悬架力、轮心、接触点、车身姿态、速度、加速度等 |
| state_si / target_next_si | 23 维状态，18 维下一步目标，按 channels 从前后原生数据换算 |
| pit_ego | 8 维长、宽、深、相对 x/y、相对航向、中心距离、方位角 |
| pit_vertices_ego_m / pit_edge_center_x_ego_m | 4×2 个车体坐标和两条坑沿中心的相对纵向位置 |
| actions_native_si | 40×9，每 0.5 ms 实际施加的四轮转矩、四角悬架力和方向盘角。轮序 FL/FR/RL/RR，单位 N·m、N、rad |
| actions_commanded_si / actions_mean_si | 区间首步实际施加值、40 步平均值 |
| stage / phase / target_wheel | 阶段、状态机、物理目标轮位，字节字符串。宽坑目标轮位为空，按前后轴解释 |

actuator.npz 中 request_native 为每个区间首步的专家原始请求，applied_native 为限幅后施加值，转向单位为度，训练包 SI 数组中为弧度。另含功率、功、限幅及速率冲突信息。按 t0_s 对齐前 samples 行，尾部可能多一行未凑齐 40 步的记录。模仿原始专家与学习实际执行动作要区分这两类标签。浅坑期望速度读取 speed_command.target_kph。深坑分段调速，不提供虚构的单一恒速目标。

## 开发验证范围

- 两期共 2,048 个本地 ID 和 2,048 个远端 ID 均唯一。逐层比对通过用户审核的 46 行配额。1,184 个带深度的几何点，合并配对后共 1,136 个分组。宽坑左偏、居中、右偏分别为 148、24、148 轮。深坑和浅坑生成的输入均经各自计划加载器检查。按本轮历史排除记录重新生成与本地计划一致。没有对 2,048 轮逐个启动求解。
- 复核现有 22 条交接轨迹和一条宽坑轨迹的状态、动作、场景和 FSM。交接轨迹虽有 22 个不同的训练包文件摘要，但只有 18 个不同的原生状态与动作联合摘要。例如 S9AL 与 S9CL 的几何不同，状态与动作却完全相同。因此正式计划增加了运动组合排除，上传前还要查实际轨迹摘要。
- 使用两个已有 QA 副本（S9AL 4,350 步、D10AR 4,253 步）在服务器 `/home/ps/wangxiang/ddev-dynamics/datasets/_qa/r7_2048_interface` 测试三文件接收和二次回读。两份均校验通过，第二次未重复上传。断网中断、仅补传、继续采集、日志归档、异常文件拒绝使用本地隔离测试。未向正式目录写入本批轨迹，未启动训练。
- 本机工作区测试为 742 项通过，10 条依赖弃用警告。
