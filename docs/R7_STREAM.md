# R7 正式采集与续传

该入口只用于本机冻结的 `r7_2048` 计划，依赖原有计划、配置和服务器连接。样本划分、双专家、车辆、轮胎及数据字典沿用 [R7 说明](R7_CAMPAIGN.md)。以下参数只适用于正式采集的独立入口。

## 进度与恢复

- 查看进度用 `python -u scripts/run_r7_campaign.py --watch`。本地合格数和服务器确认数分别显示，求解进程正常退出还需经过质量筛查。
- 静态预检用 `python -u scripts/run_r7_stream.py`。它不会启动求解或上传，也不代表已经验证远端数据。
- 只有原有采集进程和自动恢复进程均已结束后，才可从本项目根目录运行 `python -u scripts/run_r7_stream.py --execute`。禁止并开第二个采集入口。保留锁、现有工作区、计划及全部回执。
- 续传时先复核版本、已有本地证据、轨迹登记和远端回执。对已有完整数据继续审核和交付。发现摘要冲突、残缺目录或质量失败时，保留现场排查，禁止覆盖或用其他工况替换。运行期间不要改写脚本或切换分支，换行符变化也会改变文件哈希。
- 遇到故障先看 `runs/_batches/r7_2048_<分段>/` 下的 `training_batch.json`、`delivery.json`、`stream_times.jsonl` 和 `stream_version.json`。若须回退，先确认队列已退出，核对本地和服务器清单，保留未交付的原始文件和工作区，再按原计划锁定版本恢复。不要清空台账。

## 并行与数据保证

两个独立原生进程领取下一条可用工况。每 4 轮组成一组，质量检查和交付可与下一组求解重叠。前期浅坑和深坑预实验均观察到第三路等待，不能根据进程数推断实际并行能力。

默认同时传输两组，每组最多两个上传连接。按计划顺序提交回执。每轮交付 `training.json`、`training.npz`、`actuator.npz`、`result.json` 和 `run_manifest.json`。远端回读通过、本地证据再次核对后才写入已确认清单。完整组成功后按原有逻辑无损压缩日志。

交付队列默认最多 3 组，另有当前组和预取组。磁盘余量低时缩小队列，预留 20 GB。网络长期跟不上时，队列会限制新增求解，避免未交付文件占满磁盘。分段结束等本段交付收尾。最终以四个分段共 2,048 个唯一计划 ID 的验收与远端核验为准。

## 回归检查

在本机项目环境设置 `PYTHONPATH=src;scripts`，执行以下命令。它不执行正式工况。

```powershell
python -m pytest -q tests/test_r7_stream.py tests/test_r7_runtime.py tests/test_r7_campaign.py tests/test_r7_request_trace.py tests/test_r7_sampling.py
```
