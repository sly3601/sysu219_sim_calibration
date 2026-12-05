# Suspending 真机数据采集

用现有的 219_ws 真机程序运行 5 号 `suspending`（MPC+IK）。本工程的采集入口只在试验结束后读取原程序生成的日志，不参加 ROS 2 控制或推理。

## 上游原始代码

`upstream/219_ws/` 是原始代码与说明的选定快照，保持上游目录和文件字节，用于核对采集字段、MPC 配置及运行入口。实际真机运行沿用已经验证的 219_ws ROS 2 安装。原始快照只供查阅。[逐文件校验清单](../../upstream/219_ws/source_manifest.json)[219_ws 原始版本](https://github.com/sly3601/219_ws/tree/1a730c8a147fc08a91d95488110fb0d0a996d99e)

公开版本中的 `Csv_DebugMode` 已打开。运行中的安装应产生 `/tmp/suspending_run_<pid>_<timestamp>_run<N>.json`、`_chunk<M>.csv` 和 `_rev<R>.json`。5 号模式正常退出后，后台记录器先关闭 CSV，再把运行清单标记为 `complete: true`。[上游日志说明](https://github.com/sly3601/219_ws/blob/1a730c8a147fc08a91d95488110fb0d0a996d99e/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/docs/TrottingDebug.md#L1-L30)

## 真机流程

1. 用已经验证的低 Q 配置和平时的操作流程。正常站稳后切入 5 号，先记录原地踏步，再记录平常的起步、短距离匀速行走和收速。无速度指令时的踏步和有指令时的行走可在同一轮按先后顺序采集。
2. 采完后用原有操作退回站立，等原控制器落盘。日志从进入 5 号之后开始，5 号之前的独立站立状态在这组记录之外。
3. 在真机 Ubuntu 上的**本工程根目录**列出已记录的运行并选择具体轮次。也可以把原始日志拷到另一台机器，再用 `--source` 指向那个目录。

```bash
python3 -B collect_suspending.py --list
python3 -B collect_suspending.py --run 'suspending_run_<pid>_<timestamp>_run<N>'
```

上面的第二条命令要替换为第一条实际列出且标记为 `closed`、`hardware` 的运行名。默认输入目录是 `/tmp`。如果列表中没有本次运行，先核对实际使用的程序是否生成了上述日志文件，再确认已退出 5 号。

## 文件与字段

输出固定在本工程的 `data/ground_trials/<运行名>/`。一轮的所有 CSV 分片、实际生效参数快照和运行清单放在一起，并记录文件校验和。这个目录可直接纳入本仓库的 Git 跟踪。原始分片默认按字节保存。单个文件超过 95 MiB 时使用无损 gzip，清单记录原始与归档文件的校验和。

- 每个运行只归档自身的分片与参数版本。真实运行标志来自日志里的 `use_sim_time=0`。
- 关节量包括实测角度和角速度、最终目标角度和角速度、前馈力矩以及生效的 KP/KD。四腿按 FR、FL、RR、RL 排列，每腿按髋、大腿、小腿排列。
- `imu_0..3` 是原始姿态四元数 wxyz，`imu_4..6` 是角速度，`imu_7..9` 是加速度。关节和 IMU 的控制器快照时间、原日志已有的硬件接收序号或时间戳均随 CSV 保留。
- 参数快照保留实际生效的 MPC Q/R/S、步态和控制设置。平动位置、速度是控制器估计。接触列区分计划接触和可用的观测。驱动回传的力矩与估计足力应按相应传感和模型含义使用。
