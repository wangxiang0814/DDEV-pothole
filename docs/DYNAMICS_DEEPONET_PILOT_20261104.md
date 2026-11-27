# DDEV 动力学代理预实验记录（2026-11-04）

## 实际范围

本轮新增的是独立、可选的动力学数据链路和小型 Branch–Trunk 基线。原有 `wheel_lift` 与 `shallow_press` 控制器、求解器步长、车型源文件和既有双机推理网关均未修改。最初的受控扰动批次用于数据管线测试；用户随后指定优先采集已验证离散工况下的单轮深坑 `wheel_lift` 专家轨迹。深坑批次使用 `expert_wheel_lift_20261104_` 前缀，与先前浅坑和非专家数据隔离。用户将这一阶段的目标定为 10–20 条独立深坑轨迹及模型验证。

本机 TruckSim 2019 求解步长仍为 0.5 ms。`run_stepwise` 在 `vs_integrate_io` 前读取 `state_before` 与动作，积分后读取 `state_after`；每 20 步采一条，即 100 Hz。服务器训练窗每隔一个样本取 50 Hz，历史 25 步（0.5 s），未来 50 步（1 s）。接触标签由 `CmpT_*i > 0.01 mm` 推断，按最近原生样本取值，不对事件线性插值。

深坑专家场景使用固定单轮坑形：坑前缘全局 X=101.1 m、长度 0.8 m、宽度 0.9 m、深度 0.2 m、边缘过渡 0.05 m、横向中心 Y=-0.63 m。标准起点 X=99.4 m，`vehicle-start-offset-m` 在所选清单中为 -0.2/0.15/0.3/0.4 m；附着系数为 0.55/0.6/0.7/0.95。标准前轮目标/最低坑内速度为 3.4/3.0 km/h，后轮 3.6/3.0 km/h；已验证的高速配置为 3.8/4.2 km/h 目标速度。反馈延迟采用 40/60/80 ms 离散值，支撑力脉冲为 -400/0/+400 N。所有组合来自推荐清单，未作连续 LHS 或笛卡尔积组合。12 条采集顺序、各自噪声种子及训练划分见 `configs/dynamics/deep_expert_pilot_20261104.json`、`configs/wheel_lift/recommended.json` 和 `configs/dynamics/deep_expert_split_20261104.json`。

## 现有链路与目录

通信沿用 DDEV_π0.5 工程已经部署的 Tailscale/OpenSSH 别名 `ddev-pi`。不开放端口、不复制私钥、不使用现有 18767 推理网关传数据。每 Episode 在 Windows RAM 中有限缓冲并压缩，SSH stdin 直送 Ubuntu；收到服务器 SHA256 与持久化 ACK 后才释放缓冲。服务器独立根目录为 `/home/ps/wangxiang/ddev-dynamics`，位于原有约 1.9 TB 文件系统（本轮检查可用约 1.6 TB），与 `/home/ps/wangxiang/DDEV_pi0.5` 及其模型权重分开。

Ubuntu 接收端验证 SHA256、字段、数组长度、有限值、严格递增时间、动作及状态维度，然后写 `.part` HDF5，`fsync` 后以硬链接原子发布 `.h5`。重复 Episode ID 且相同内容返回 `duplicate`；不同内容报冲突。断网、接收失败或本机 RAM 样本上限达到时直接中止，不落本地数据集。每轮 TruckSim 必需的原生运行文件仅存在项目 `tmp/dynamics_native_*` 临时副本，正常完成后移除。

## 字段、单位与可观测性

原始 HDF5 字段：`t0_s [N]`、`t1_s [N]`、`state_before_native [N,126]`、`actions_commanded_si [N,9]`、`state_after_native [N,126]`。126 个导出字段的名称和原生单位逐项保存在 `metadata_json.channels`。动作顺序为 FL/FR/RL/RR 的轮端有符号转矩 N·m、同轮序悬架 ADD 力 N、方向盘角 rad；最后一项**不是前轮转角**，原生 `IMP_STEER_SW` 为 deg。轮端负转矩不等同于独立摩擦制动器。车辆坐标约定来自当前模型：全局 +X 前、+Y 左、+Z 上；`Jnc` 正值为压缩。

当前首版网络输入使用 22 个经已核验单位转换的状态：`Xo, Yo, Zo, Vx, Roll_E, Pitch, Yaw, AVx, AVy, AVz`，四轮 `AVy_*`，四角 `Jnc_*`、`JncR_*`。输出头为这 22 个状态，再加四角 `FsExt_*`、四轮 `Fz_*`、`Fx_*`、`Fy_*`，共 38 个连续量；另有 4 个轮地接触 logit。几何输入为深度、长度、宽度、附着系数 4 维；绝对起点位置当前固定，未变成网络输入。原生已有 `Z_*`、`Zgnd_*` 等字段，首版未纳入输出。`Vy/Vz`、可验证的四轮垂向速度、原生布尔接触以及 9 维执行器全部实际回读目前并不齐备；`My_US_*`、`FsExt_*` 可提供 8 路实际输出监督，真实方向盘执行角尚未单独验证。未知信号不填零。

网络：Branch 为历史 `[25,22]` 状态、`[25,9]` 动作和 `[4]` 几何的两层宽度 128 MLP；Trunk 为未来 `[50,9]` 动作与时间位置的宽度 128、4 注意力头、2 层因果 Transformer；逐时刻特征相乘后输出 `[50,38]` 与 `[50,4]`。动作梯度可以反传。归一化仅用训练 Episode 拟合。窗口按完整 Episode 分组，随机种子及车型哈希相同的重试进入同一 split；固定场景 smoke 数据**不构成未见坑形泛化测试**。深坑批次使用 `configs/dynamics/deep_expert_split_20261104.json` 明确指定完整 Episode 划分，同一噪声种子的一组附着与起点变化整体留作测试；这仅能评价已验证离散参数点的外推，不能宣称未见坑形泛化。

## 复现命令

在 Windows 项目根目录执行深坑专家批次。配置仅引用 `configs/wheel_lift/recommended.json` 中历史原生 PASS 的离散工况；接收端环境变量指向现有 SSH 链路和独立数据目录。已完成的 Episode 由服务器查询跳过，失败的本地运行目录使用新的 attempt 后缀，不覆盖旧运行。

```powershell
$env:DDEV_DYNAMICS_RECEIVER='/home/ps/wangxiang/ddev-dynamics/server/ddev_dynamics/receive_episode.py'
$env:DDEV_DYNAMICS_REMOTE_PYTHON='/home/ps/wangxiang/DDEV_pi0.5/.venv/bin/python'
$env:PYTHONPATH='src'
python scripts/collect_deep_experts.py --config configs/dynamics/deep_expert_pilot_20261104.json
```

早期非专家扰动管线测试的复现命令（与本次深坑专家训练数据隔离）：

```powershell
$env:DDEV_DYNAMICS_RECEIVER='/home/ps/wangxiang/ddev-dynamics/server/ddev_dynamics/receive_episode.py'
$env:DDEV_DYNAMICS_REMOTE_PYTHON='/home/ps/wangxiang/DDEV_pi0.5/.venv/bin/python'
$env:PYTHONPATH='src'
python scripts/collect_dynamics_pilot.py --source-model runs/shallow_press/right_track/preview_released_right_d4_20261024_001/model --count 12 --duration-s 8 --lhs --seed 20261106 --prefix dynamics_lhs_pipeline_20261104
```

Linux 检查和训练（选择唯一的新 `run-id`）：

```bash
cd /home/ps/wangxiang/ddev-dynamics/server/ddev_dynamics
/home/ps/wangxiang/DDEV_pi0.5/.venv/bin/python audit_dataset.py --root /home/ps/wangxiang/ddev-dynamics
/home/ps/wangxiang/DDEV_pi0.5/.venv/bin/python train.py --root /home/ps/wangxiang/ddev-dynamics --run-id deep_expert_final_20261104 --episode-prefix expert_wheel_lift_20261104_ --split-manifest /home/ps/wangxiang/ddev-dynamics/configs/deep_expert_split_20261104.json --epochs 15 --batch-size 16
/home/ps/wangxiang/DDEV_pi0.5/.venv/bin/python evaluate.py --root /home/ps/wangxiang/ddev-dynamics --run-id deep_expert_final_20261104 --episode-prefix expert_wheel_lift_20261104_
```

本地只取回单个测试窗口的评价 JSON，生成报告 PNG，不取回原始 Episode：

```powershell
python scripts/render_dynamics_report.py --run-id deep_expert_final_20261104 --output reports/deep_expert_pilot_20261104/final
```

## 已知限制与判断标准

固定模型脉冲管线批次的车身几乎静止、无接触切换。该批次只能证明采集、传输、持久化与可微训练代码可运行；不能用其中的 100% 接触准确率声称接触事件预测有效。初版低速 LHS 扰动在内部轮胎模型上已真实经过坑槽并产生 FR 接触切换，但它仍未调用专家策略。必须在几何独立测试集上观察多步预测与事件时刻误差，并比较有限差分，才可宣称动力学代理通过预实验。

外部 MF52 旧运行副本引用已消失的临时 `.tir` 文件，不能当作可复现源模型；本轮移动探针改用能通过 `probe_solver` 的内部轮胎副本。一次失败探针留下项目 `tmp/dynamics_native_4t2omj82` 模型临时副本，递归删除命令被自动审批策略拒绝，尚未清理；该目录不是已收集的数据集。

历史专家结论：抬轮专家在推荐清单列出的离散深坑工况有完整原生 `PASS`，具体范围见根目录 README 和 `configs/wheel_lift/recommended.json`；浅坑专家在固定假设下有若干 `SIMULATION_PASS`，尚无完整安全 `PASS`，10 cm 宽坑与部分 8 cm 工况仍失败。本轮数据采集没有重新执行这些专家验收，不能把历史结果算作本轮已采的专家 Episode。
