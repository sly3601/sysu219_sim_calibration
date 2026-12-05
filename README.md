# SYSU219 真机到仿真标定

用 219_ws 已公开的左前腿悬空日志，在 Windows 的 Isaac Sim／Isaac Lab 中回放实机指令，估计在该工况下适用的执行器修正。此次实验使用的机身、关节坐标和测试动作均来自旧记录。标定脚本只在仿真中回放。真机采样使用本工程自带的 219_ws。

## 数据源

- `data/fixed_base_reference.csv` 是从 219_ws 的原始 `samples.csv` 提取的正式段。保留静态、单关节、联合运动和独立验证，分段时间轴以控制器实际单调时间戳为准。CSV 可直接查看。
- `data/reference_manifest.json` 记录上游版本、原始文件指纹和输出字段。联合运动的三段用于选参数，两段独立验证只用于验收。
- 实测关节角和速度来自编码器接口。力矩列为驱动回传估计。关节目标和增益在控制器接口采样，电机总线的实际收发时间不在这次档案内。
- 归档有 71,554 条正式采样，其中 18,692 条属于独立验证。原始数据、机械固定方式和关节坐标的记录见上游说明。[219_ws 公开原始档案](https://github.com/sly3601/219_ws/tree/1a730c8a147fc08a91d95488110fb0d0a996d99e/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/dynamics_identification/data)

## 实验流程

1. **固定机身。** 仿真运行时将机身锁定，只释放左前腿三个关节，保留运动链上的质量、质心和惯量。实验模型从采数时的公开 URDF 快照裁剪，包含沿左前腿连接的转子和脚端惯性。模型用于复现实验夹具内的悬空响应。
2. **回放关节指令。** 对齐每段起始姿态，按实测时间戳零阶保持关节目标。逐步计算记录中的位置、速度 PD 和前馈。仿真按固定步长推进，在同一时间轴比较实测和仿真。关节角、速度和样本时间在原始单位中处理。
3. **先测基线再选参数。** 基线的额外延迟为 0 ms，力矩响应时间常数为 4 ms。在给定范围内用固定种子的 Halton 采样并加入参数边界对照，用联合运动段的轨迹误差选出候选，随后单独报告留出段上的误差。这里借鉴 PACE 的真机指令回放和留出验证，搜索使用少量连续参数候选。[PACE 原方法](https://arxiv.org/html/2509.06342v2#S2)
4. **判断能否迁移。** 日志只支持把估出的参数解释为这个仿真模型和悬空工况下的等效修正。若最优值靠在搜索边界，结合分段误差和候选表判断参数是否有足够证据。整机迁移需要用低 Q `suspending` 的落地记录在相同速度指令下复核。验收指标是关节角／速度、IMU 俯仰／横滚和落地冲击。里程计只参与原控制器闭环。

## Windows 运行

在本工程根目录使用现有的 Isaac Lab Python 环境。本机用 Isaac Sim 5.1.0 验证。CSV 已随仓库提供，可以直接回放。第一次启动若出现 Omniverse 许可提示，由运行者在终端确认。

```powershell
conda activate isaaclab
python replay_isaac.py --headless --device cuda:0
```

结果写入 `results/fixed_base_fit.json`。其中记录搜索范围、每组候选的误差和基线、选中模型在拟合段与验证段的分关节误差。可用 `python replay_isaac.py --help` 查看采样数、分段和输出路径选项。

复核数据提取时，下面的命令从公开的固定版本下载原始记录，校验 Git blob 后再提取表。也可以使用 `--source` 指向已有的上游数据目录。这两种方式使用同一份输入指纹。

```powershell
python -B extract_reference.py
```

## 本机复验

Windows 的 RTX 4060 Ti 跑完 33 组候选。每组回放 3 段联合动作和 2 段独立验证，仿真步长 2 ms，每段约 40 秒。

| 方案 | 额外延迟 | 力矩响应时间常数 | 拟合关节角 RMS | 独立验证关节角 RMS |
| --- | ---: | ---: | ---: | ---: |
| 仿真基线 | 0 ms | 4 ms | 1.071° | 1.107° |
| 按拟合段选出的候选 | 0 ms | 0 ms | 1.061° | 1.099° |

独立验证差约 0.008°。在这批悬空数据和搜索范围内，增加额外延迟没有改善跟踪。0 ms 响应是模型搜索的边界值，这个小幅差异不足以确定真机电机响应时间。公开的[本机验证报告](verification/fixed_base_fit.json)包含全部候选和分关节误差。
## 落地 MPC 采样

真机 5 号 `suspending` 每次运行自动在本仓库的 `data/ground_trials/` 创建独立目录，直接保存 CSV 和实际生效的 Q/R/S 快照。运行流程和采样字段见[真机采集说明](data/ground_trials/README.md)。

### 只部署这个新工程

本工程的 [219_ws/](219_ws/) 已包含 219_ws 上游完整源码，由固定提交 `1a730c8a` 导入。[源码来源清单](verification/219_ws_source.json)

真机主机只需同步本工程。下面每个代码块都从**本工程根目录**开始执行，构建、加载环境和启动使用内部的 `./219_ws`。

Ubuntu 需要已安装的 ROS 2 Humble、Gazebo Classic 与 ROS 2 Control 依赖。构建当前控制器还需要串口 C++ 库和位于 `/opt/onnxruntime` 的 ONNX Runtime C++ 1.18.1。首次配置机器时，按原项目的环境安装说明准备依赖，再按下文构建。真机串口别名沿用已有的 `/dev/sysu219/ttyACM0` 至 `ttyACM4` 映射。[上游依赖安装说明](https://github.com/sly3601/219_ws/blob/1a730c8a147fc08a91d95488110fb0d0a996d99e/readme.md#L1-L74)

### 构建内置 219_ws

按机器算力选一种。安装结果在本工程的 `219_ws/install/`。两套命令都为 Gazebo 预演构建它需要的编码器插件。

**算力充足的主机**

```bash
source /opt/ros/humble/setup.bash
cd ./219_ws
colcon build \
  --base-paths src \
  --packages-up-to ocs2_core leg_pd_controller sysu219_guide_controller sysu219_description keyboard_input hardware_sysu219 tools \
  --symlink-install \
  --event-handlers console_direct+ \
  --continue-on-error \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_GAZEBO_PHYSICS_DEBUG=ON
```

**算力较弱的主机，单线程顺序编译**

```bash
source /opt/ros/humble/setup.bash
cd ./219_ws
MAKEFLAGS="-j1 -l1" CMAKE_BUILD_PARALLEL_LEVEL=1 \
colcon build \
  --base-paths src \
  --executor sequential \
  --packages-up-to ocs2_core leg_pd_controller sysu219_guide_controller \
    sysu219_description keyboard_input hardware_sysu219 tools \
  --symlink-install \
  --event-handlers console_direct+ \
  --continue-on-error \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_GAZEBO_PHYSICS_DEBUG=ON
```

上游有一个 OCS2 示例的 XML 声明会触发清单解析提示。`ocs2_legged_robot` 示例不在上面两套构建的依赖链中。

### 已经构建过

沿用现有的 `219_ws/build/` 和 `219_ws/install/`。这次启动和采集修正只改 Python 文件。若已按上面的 `--symlink-install` 构建，同步后原命令可以直接启动。若原来使用的是复制式安装，更新安装目录里的那一个 launch 文件即可，见本节末尾。

### 两个终端先加载同一个已有环境

终端 A 和终端 B 都执行下面这段。可以从新工程根目录或内部 `219_ws/` 运行。环境加载成功后再执行各自的启动命令。

```bash
project_root="$(git rev-parse --show-toplevel)" && \
if [ -f "$project_root/219_ws/install/setup.bash" ]; then
  install_setup="$project_root/219_ws/install/setup.bash"
else
  install_setup="$project_root/install/setup.bash"
fi && \
source /opt/ros/humble/setup.bash && \
source "$install_setup"
```

这段命令沿用已存在的安装目录。如果两处都有旧安装，以你原来跑通那份的 `install/setup.bash` 为准。

### 终端 A：先运行 Gazebo，结束后再运行真机

```bash
ros2 launch sysu219_guide_controller gazebo.launch.py
```

预演结束后，用 `Ctrl+C` 关掉 A 的 Gazebo 和 B 的键盘，再在**终端 A**执行原来的真机命令：

```bash
ros2 launch sysu219_guide_controller robot_hardware.launch.py
```

### 终端 B：键盘控制

等 A 启动当前模式后，在**终端 B**执行：

```bash
ros2 run keyboard_input keyboard_input
```
Gazebo 仅预演。真机按原操作进入 5 号，跑完按 `2` 回固定站立。终端 A 打印 `completed_dir=...` 后，打包这一轮目录。启动和归档共用本项目既有的环境与控制器，采集详情见[真机采集说明](data/ground_trials/README.md)。

如果已构建的安装使用了复制式安装且仍在读取旧的 launch 文件，只需同步该 Python 文件。已有的编译产物继续使用。在 A 加载上述环境后运行一次：

```bash

src="$project_root/219_ws/src/quadruped_ros2_control-humble/controllers/sysu219_guide_controller/launch/robot_hardware.launch.py" && \
dst="$(ros2 pkg prefix --share sysu219_guide_controller)/launch/robot_hardware.launch.py" && \
if [ ! "$src" -ef "$dst" ]; then cp -- "$src" "$dst"; fi
```
## 来源和许可

机械参数和参考数据源自公开的 219_ws 归档。许可取自该工程的 quadruped ROS 2 control 包。见 [LICENSE](LICENSE)。
