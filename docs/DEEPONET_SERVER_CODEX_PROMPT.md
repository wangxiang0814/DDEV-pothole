# 交给服务器端 Codex 的任务提示词

在 Linux 服务器的 `/home/ps/wangxiang/ddev-dynamics/DeepONet` 内搭建 TruckSim 抬轮动力学代理模型的训练框架。目录和其中的 `datasets/` 已存在，保留已有工作。只在这个目录内写入本任务的代码、环境、处理数据和训练产物。本地 Windows TruckSim 正在采集，服务器端以只读方式读取原始上传数据。当前阶段完成框架和短跑验证，正式长训练由用户针对冻结后的数据集另行启动。

## 1. 接收数据、解包和冻结数据版本

- 原始根目录是 `/home/ps/wangxiang/ddev-dynamics/datasets/raw/wheel_lift_50hz/`。当前正式批次的 episode 目录前缀为 `lift_v1_`，计划 256 轮，128 组镜像工况。每轮包含 `training.npz` 和 `training.json`。目录名以 `.incoming-` 开头的是尚未发布的暂存。以正式前缀筛选，试跑和旧 100 Hz HDF5 数据另留原处。
- NPZ 是按轮打包的压缩 NumPy 数组。用 `np.load(path, allow_pickle=False)` 读指定数组即可，无需手工解压。先校验 JSON 的 episode ID、文件字节数、SHA256、`channels.schema_version == 2`、采样周期、字段名及单位。逐轮检查维度、有限值、时间戳单调和无断点、连续两行状态衔接。建议时间绝对容差 `1e-8 s`，相邻原生边界状态应逐元素相等。记录排除原因和重复项。相同 ID 或相同有效内容只纳入一次。
- 将每轮处理成 `DeepONet/datasets/episodes/<episode_id>/` 下的数组和元数据，可用每数组一个 `.npy` 以支持 mmap。保留秒级时间戳为 float64，训练用连续量可存 float32。至少保留状态、目标、区间首动作、区间均值、时间戳、环境 8 列、物理轮位与阶段标签，及按原始路径和 SHA256 读取 40 个动作子步和 133 路原生状态的能力。后者也可解包为可选数组。保存窗口索引而非复制每个重叠窗口，跨数据版本复用同一校验过的 episode；增量处理以原始 SHA256 和处理器版本判定。
- 提供增量 `prepare` 和显式 `freeze` 命令。每个冻结版本在 `datasets/snapshots/<id>/` 保存收录/拒绝清单、原始哈希、字段合同、处理参数、分组划分及归一化参数。原始目录变化不能影响已冻结版本。使用临时文件/目录和原子改名防止半成品进入训练。
- 采集中允许以当前完整轮次生成试跑快照。正式数据是否齐备，应对照计划 256 个唯一 ID、两侧覆盖与采集结束确认；仅看到数量接近 256 无法推断全部完成。若服务器没有计划清单，支持用户随后提供清单，或显式冻结一个标为不完整的快照。统计已收、校验通过、任务通过、完整质量通过、左右数、镜像组数和窗口数。
- 数据准入配置化。先建立 `strict` 基线，使用 `mission_pass=true` 且 `full_quality_pass=true`。另给 `mission` 对照选项，允许经过数据完整性审核的任务通过、质量未通过轮次进入动力学训练；保留标签并单独报告。数据有效性、任务结果和控制质量是不同字段。失败诊断数据先不自动并入。以 JSON `mirror_group` 为分组键，先划分后切窗；同一组左右两侧始终同属一个 split。使用固定种子或冻结的 split 文件，例如约 70/15/15；按组检查左右和场景覆盖。归一化仅用训练组，保存各字段均值、尺度和常量通道处理规则。

## 2. 核心输入、输出及物理单位

每行是一个状态转移。轮序统一为 **FL、FR、RL、RR**，TruckSim 后缀依次为 **L1、R1、L2、R2**。左右场景均用实际物理轮位和符号。程序必须按 JSON 中名称定位并检查顺序和单位，不能靠列数猜测。下列 SI 数组直接使用，不重复单位转换。

| 数据 | 字段与顺序 |
|---|---|
| 状态 `state_si[N,23]` | `Vx_SM,Vy_SM,Vz_SM`（m/s）；`AVx,AVy,AVz`（rad/s）；`Roll_E,Pitch`（rad）；`Zcg_SM`（m）；四轮 `AVy_*`（rad/s）；四角 `Jnc_*`（m）；四角 `JncR_*`（m/s）；`Steer_L1,Steer_R1`（rad） |
| 动作 `actions_commanded_si[N,9]` | 四轮转矩（N·m）、四角主动悬架力（N）、方向盘指令（rad）。方向盘指令与两个实际前轮转角是不同物理量 |
| 环境 `pit_ego[N,8]` | 按存储顺序 `length_m,width_m,depth_m,dx_ego_m,dy_ego_m,heading_ego_rad,distance_m,bearing_ego_rad`。首版用前七列，方位角保留作诊断或扩展配置 |
| 目标 `target_next_si[N,18]` | `Vx_SM,Vy_SM,Vz_SM`（m/s）；`AVx,AVy,AVz`（rad/s）；四轮 `AVy_*`（rad/s）；四轮 `Fz_*`（N）；四角 `Jnc_*`（m） |

Vx/Vy 为簧载质心车身轴分量，Vz 是 TruckSim 定义的簧载质心 `nz` 垂向速度，保持原定义。高度为簧载质心的世界 Z，悬架 `Jnc` 为压缩方向的原生行程。坑槽坐标是用同一行的 `Xo/Yo/Yaw` 转换出的仿真几何真值，自车 X 向前、Y 向左；`heading_ego_rad` 是坑轴相对车身的角度，`bearing_ego_rad` 是车身指向坑中心的方位，两者应区分。模型只接收锚点的坑槽参数。后续时刻的真实坑位置、阶段标签、未来轮载和未来车身状态不能作为输入。阶段、轮位和其余动力学通道用于诊断和扩展。

## 3. 50 Hz 时序合同，必须写单元测试

定义第 i 行的 `t0_s[i]=t_i`、`t1_s[i]=t_{i+1}`。行 i 的 `state_si[i]` 对应动作前状态 x(t_i)，`actions_commanded_si[i]` 是区间 [t_i,t_{i+1}) 的首条实际下发指令，`target_next_si[i]` 对应积分后的 18 维输出 y(t_{i+1})。每个区间是 **20 ms（50 Hz）**，由 40 个 TruckSim **0.5 ms** 子步组成。数据已经是 50 Hz，不能再次降采样。

令 k 为锚点 t_k，采用零起始数组索引和 Python 左闭右开切片。明确选用 **0.50 s 两端点都包含的状态历史**，所以是 26 个状态点和 25 个历史动作区间。

| 用途 | Python 切片 | 形状与时间 |
|---|---|---|
| 历史状态，含当前状态 | `state_si[k-25:k+1]` | [26,23]，−0.50 s 至 0 s |
| 历史动作 | `actions_commanded_si[k-25:k]` | [25,9]，从 −0.50 s 起的 25 个完整区间，末区间止于 0 s |
| 当前环境 | `pit_ego[k,:7]` | [7]，t_k 同帧 |
| 未来候选动作 | `actions_commanded_si[k:k+100]` | [100,9]，区间首时刻为 0.00 至 1.98 s，最后区间止于 +2.00 s |
| 未来监督目标 | `target_next_si[k:k+100]` | [100,18]，目标时刻 +0.02 至 +2.00 s |
| 查询时刻 | `tau[q-1] = q × 0.02`，q=1…100 | [100,1]，可除以 2.0 做无量纲输入 |

有效锚点是 `25 <= k <= N-100`，步幅 1 时每轮最多 `max(0,N-124)` 个窗口。目标第一项是 `target_next_si[k]`，它已指向 t_{k+1}，不得再加一行。禁止跨 episode、跨缺帧、未来状态填补历史或对尾部做重复填充。窗口步幅可配置，验证和测试的定义固定。用可辨识的合成序列验证首尾锚点、首末标签、历史/未来动作无重叠和 2.00 s 终点。真实样本检查每区间 0.02 s、相邻 `t1/t0` 衔接、`state_after_native[:-1]` 等于 `state_before_native[1:]`，并检查动作首条与 `actions_native_si[:,0,:]` 对齐。

首版训练使用 50 Hz 区间首动作，与将来的候选控制序列接口一致。它是对实际 40 个子步指令的近似。区间均值和子步动作只作误差审计或在显式版本化实验中比较。训练时未来候选动作用专家真实下发指令，推理时由调用者提供待评估的动作序列。一个查询 +qΔt 只能使用前 q 个未来动作区间，防止后续闭环专家动作泄露当前查询的响应。动作改变后，训练集是否覆盖相应反事实响应需要另行验证。

## 4. 安装 DeepONet 并适配接口

用 DeepXDE 官方仓库的 PyTorch DeepONet 实现。先检查服务器可用 Python、PyTorch、GPU/CUDA 和已有目录。新建本目录的独立 Python 环境，记录 Python/PyTorch/CUDA 版本，选择与服务器兼容的 PyTorch；不要修改系统 Python 或其他项目环境。将 upstream 源码放在 `third_party/deepxde`。首次安装示例为

```bash
cd /home/ps/wangxiang/ddev-dynamics/DeepONet
mkdir -p third_party
git clone https://github.com/lululxvi/deepxde.git third_party/deepxde
git -C third_party/deepxde rev-parse HEAD
python3 -m venv .venv
source .venv/bin/activate
# 按本机 CUDA 或 CPU 环境安装兼容的 PyTorch。
python -m pip install -e ./third_party/deepxde
export DDE_BACKEND=pytorch
```

若已存在克隆，检查其远程和工作区后复用。将实际验证过的 commit SHA 写入环境锁定文件和 README，复现时 checkout 该 SHA。适配器、数据集和训练脚本放在本项目自己的源码目录，通过公共接口调用 upstream，避免修改第三方仓库。旧目录中的试点 HDF5 脚本可查阅，但其字段和时域与本合同不同。

实现 `predict(state_hist[B,26,23], action_hist[B,25,9], pit_now[B,7], action_future[B,100,9]) -> y[B,100,18]`，输入输出对外为 SI，封装归一化和逆归一化。首版可用官方配对查询的 `DeepONet`，令 trunk 输入单个相对查询时间，branch 输入展平的状态历史、动作历史、当前环境、经过前缀掩码的 100×9 未来动作及 100 位有效掩码，合计 **1830 维**。在归一化后置零被屏蔽的动作。18 个输出可选 `multi_output_strategy="split_branch"`，branch 末层宽度为 `18 × p`、trunk 末层宽度为 `p`。训练可以每窗口随机采若干查询时刻，评估返回完整 100 步；用分块评估控制显存。若改用因果编码器共享前缀计算，保持同一外部接口，并测试修改未来后缀不会改变先前输出。验证 batch 大小大于 1 时的轴顺序，避免笛卡尔积与逐样本配对混淆。

## 5. 训练、终端看板与验收

- 提供可复制的命令完成 `prepare → freeze → train → evaluate → resume`，用配置文件集中设置数据版本、筛选、步幅、模型宽度、种子、设备、批大小和超参数。按可复现的训练 split 做标准化，MSE 等损失在归一化后计算；输出真实 SI 单位下的逐通道 MAE、RMSE。将 test 保持为最终独立评估。
- 终端看板建议用 Rich。数据处理显示已发现、已校验、跳过、失败、左右和窗口数；训练显示 epoch、step、完成百分比、速度、ETA、学习率、训练/验证损失、设备和显存、最近与最佳 checkpoint。支持 `--no-live` 或非 TTY 时输出有时间戳的普通文本，适合 tmux、SSH 和日志重定向。持久化 `metrics.jsonl`、文本日志和运行配置。
- 保存 `last` 和 `best` checkpoint。恢复训练包含模型、优化器、调度器、epoch/step、随机状态及数据快照标识。不同数据版本的恢复行为需显式。至少报告 0.2/0.5/1.0/2.0 s 的误差，并按左右侧和关键阶段分析车速、四轮轮载、悬架行程及主要输出。报告与简单持续值基线的比较，若基线的某个初始量需要额外真值，应单独标明。
- 用当前已到达数据做小规模冒烟测试。验证至少一对镜像轮的字段、窗口和划分；跑实际前向、反向、短训练、保存、断点恢复和评估；对一个真实窗口打印最前和最后一项的时刻及形状，并验证查询后的动作修改不影响该查询结果。有 GPU 则验证 GPU，若只能使用 CPU 则明确记录。给出框架路径、依赖版本、实际执行命令、通过/失败、当前数据快照与正式启动方法。
