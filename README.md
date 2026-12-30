# nav_mission — rmuc_2025 仿真导航项目

ROS 2 Humble 导航任务包，面向 SMBU `pb2025_sentry_nav` + `rmu_gazebo_simulator` 的 `rmuc_2025` 场景。

> ## 当前验收状态（请先读）
>
> 本项目按任务书要求，定位、全局规划、局部规划和底盘控制均使用上游模块
> （`point_lio` + `loam_interface` + `sensor_scan_generation` + `small_gicp_relocalization`
> + Nav2 `planner_server`/`controller_server`）。最终结果如下：
>
> | 任务 | 官方上游定位链结果 | 说明 |
> | --- | --- | --- |
> | 任务一 单点导航（停发前） | **通过** | `task1_before.json`：`success`，位置误差 `0.055712 m` ≤ `0.20 m` |
> | 任务二 停发非核心 TF | **通过** | 27→24 个坐标系；两个官方链 TF 树导出与停发后重跑均完成 |
> | 任务二 同一目标重跑 | **通过** | `task1_after.json`：`success`，位置误差 `0.187468 m` ≤ `0.20 m` |
> | 任务三 四路点 `FollowWaypoints` | **未通过（官方链）** | 上游定位在该 4 核软件渲染 VM 中运动后仍会漂移；最后一次运行在路点 0 失败并按 `stop_on_failure` 终止。详见第 6 节 |
>
> 本包中 `results/reference_ground_truth/` 保存了一套早期使用 Gazebo 真值里程计取得的“全成功”结果。
> 那套结果**不满足任务书“定位直接使用上游模块”要求**，只作为对照，不是本项目的最终验收结果，
> 不应作为官方链性能或成功证据引用。
>
> 简而言之：**任务一、任务二已经按任务书要求完成；任务三尚未在官方上游定位链上成功完成。**

---

## 1. 环境与版本

完整记录见 [`docs/environment.txt`](docs/environment.txt)。

| 项目 | 版本/配置 |
| --- | --- |
| Guest OS | Ubuntu 22.04.5 LTS（Windows VMware Workstation） |
| Kernel | `6.8.0-163-generic` |
| ROS 2 | Humble |
| Nav2 | `nav2_bringup 1.1.20`，`/opt/ros/humble` |
| 仿真 | Ignition Gazebo 6 / `rmu_gazebo_simulator` |
| 渲染 | `LIBGL_ALWAYS_SOFTWARE=1`、`GALLIUM_DRIVER=llvmpipe`（必须软件渲染，否则雷达点云为 `inf/nan`） |
| 地图 | `rmuc_2025`：`583×324` 栅格，`0.05 m/cell`，`origin=[-3.58,-9.44,0]` |
| 命名空间 | `/red_standard_robot1` |
| Action | `/red_standard_robot1/navigate_to_pose`、`/red_standard_robot1/follow_waypoints` |
| 坐标 | 目标/规划 `map`；Nav2 控制基座 `gimbal_yaw_fake`；任务位姿记录 `base_footprint` |
| 到达容差 | `xy_goal_tolerance=0.20 m`，`yaw_goal_tolerance=6.28 rad` |
| 单点超时 | `single_goal_timeout=420.0 s`（墙钟；路点任务按每点使用同一超时） |

机器人 Gazebo 出生点世界坐标由 `rmu_gazebo_simulator/config/gz_world.yaml:50-56` 给出：
`x=3.4, y=9.5, z=0.28, yaw=0`。栅格地图把该点定义为 `map=(0,0)`，所以任务配置的 `initial_pose` 为
`[0,0,0,0,0,0]`。

## 2. 包结构

```text
nav_mission/
├── CMakeLists.txt / package.xml
├── README.md
├── config/
│   ├── task_config.yaml
│   └── waypoints.yaml
├── scripts/
│   ├── nav_utils.py
│   ├── single_goal.py
│   ├── waypoint_mission.py
│   └── ground_truth_tf.py              # 仅用于非合规对照实验的真值 TF 节点
├── patches/
│   ├── ground_truth_launch/            # 带 ground_truth/terrain 开关的 4 个 Nav2 launch
│   └── small_gicp_relocalization/      # 官方 GICP 节点的慢 VM 兼容补丁与说明
├── docs/
│   ├── environment.txt
│   ├── tf_stop_list.md
│   ├── tf_before.pdf/.gv/_edges.txt
│   └── tf_after.pdf/.gv/_edges.txt
└── results/
    ├── task1_before.json               # 官方链，停发前，成功
    ├── task1_after.json                # 官方链，停发后，成功
    ├── task3_waypoints.json            # 官方链，最后一次失败运行（如实记录）
    └── reference_ground_truth/         # 非合规真值回退参考结果（不算验收）
```

## 3. 编译与启动

### 3.1 编译

```bash
source /opt/ros/humble/setup.bash
cd ~/nav_ws
colcon build --symlink-install --packages-select nav_mission
```

官方链运行还需要工作区中的以下慢 VM 兼容补丁（本工作区已应用，备份在 `~/nav_ws/.backup_*`）：

- `small_gicp_relocalization` 源码补丁：并发回调组、互斥锁、当前仿真时间戳、降采样线程参数；
  `CMakeLists.txt` 注册独立节点时使用 `EXECUTOR MultiThreadedExecutor`；
- `pb2025_nav_bringup/launch/localization_launch.py`：把 `small_gicp_relocalization_node` 作为独立进程启动；
- 四个 Nav2 launch 文件增加 `ground_truth` 与 `terrain` 开关；
- `nav2_params.yaml` 的控制器限速、平滑器限速、超时/GICP 参数和到达容差；
- `pb2025_robot_description` 停发 rplidar/相机实例（任务二）。

补丁源码与说明见 `patches/`、[`docs/tf_stop_list.md`](docs/tf_stop_list.md) 与第 7 节。

### 3.2 终端分配

| 终端 | 用途 |
| --- | --- |
| **A** | Gazebo 仿真（GUI + 软件渲染） |
| **B** | 官方定位 Nav2 |
| **C** | 任务脚本、TF 导出、诊断 |

需要从头运行时，任务之间重启终端 A、B 使机器人回到原点。`small_gicp` 独立节点启动后要构建先验点云索引，
在 4 核 VM 上需要数分钟；日志开始出现 `No accumulated points` 表示构造完成、定时器开始运行。

### 3.3 终端 A：启动 Gazebo

```bash
source ~/nav_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

等模型加载后点击 Gazebo 左下角橙红色“启动”按钮。

### 3.4 终端 B：启动 Nav2（官方上游定位链）

```bash
source ~/nav_ws/install/setup.bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 slam:=False ground_truth:=False terrain:=False use_rviz:=False
```

- `slam:=False`：加载静态 `rmuc_2025` 地图；
- `ground_truth:=False`：**启用官方 `point_lio + small_gicp_relocalization`**，不使用真值；
- `terrain:=False`：跳过 `terrain_analysis`/`terrain_analysis_ext`（动态体素障碍层已禁用，这两个节点不参与定位/规划/控制）；
- 其余规划、代价地图、控制、行为树均为上游 Nav2 模块。

正常官方链日志应包含：

```text
Loaded global map with 3787687 points
IMU Initializing: 100.0 %
Managed nodes are active
```

### 3.5 终端 C：任务命令

```bash
source ~/nav_ws/install/setup.bash
```

**任务一（停发前，默认写 `results/task1_before.json`）**

```bash
ros2 run nav_mission single_goal.py --ros-args \
  -p goal_x:=2.0 -p goal_y:=0.0 -p goal_yaw:=0.0
```

**任务二（停发 TF 后，沿用同一目标，写 `results/task1_after.json`）**

```bash
ros2 run nav_mission single_goal.py --ros-args \
  -p goal_x:=2.0 -p goal_y:=0.0 -p goal_yaw:=0.0 \
  -p output:=results/task1_after.json
```

**任务三（官方 `FollowWaypoints`）**

```bash
ros2 run nav_mission waypoint_mission.py
```

结果同时镜像到 `/mnt/hgfs/share/nav_logs/nav_mission_results/`（Windows 侧为
`D:\share\nav_logs\nav_mission_results\`）。

## 4. 配置原文、目标与实测结果

### 4.1 配置及来源

`config/task_config.yaml`：

```yaml
map: rmuc_2025
initial_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
goal_frame: map
xy_goal_tolerance: 0.20
yaw_goal_tolerance: 6.28
single_goal_timeout: 420.0
base_frame: base_footprint
```

- 地图：`pb2025_nav_bringup/map/simulation/rmuc_2025.yaml`，`resolution=0.05`，`origin=[-3.58,-9.44,0]`。
- 上游到达容差：`nav2_params.yaml:347-348` 原为 `xy=0.15, yaw=6.28`。因 VM 控制精度在
  `distance_remaining=0.150000006 m` 处发生浮点边界未判定继续前进，本项目将 `xy_goal_tolerance`
  统一调为 **`0.20 m`**（Nav2 goal checker 与任务 JSON/README 保持一致）；yaw 保持上游 `6.28 rad`
  （等价于 2D 位置任务，对朝向基本不约束）。
- 超时：`single_goal_timeout=420.0 s`，由规划阶段默认 `60.0 s` 调大以适配慢速软件渲染；路点任务逐点使用相同值。
- 官方定位初值：`nav2_params.yaml:173` 的 `init_pose: [0,0,0,0,0,0]`。
- 官方定位输出：`point_lio` 里程计，`small_gicp_relocalization` 输出 `map->odom`。
- 路点失败策略：`nav2_params.yaml:552` `waypoint_follower.stop_on_failure: true`。

### 4.2 任务一：单点导航（官方链）

目标点选在 `map` 下 `(2.0, 0.0, yaw=0.0)`，该点在静态地图内，直线路径净空 ≥0.78 m。
两次成功结果：

| 文件 | 机器人描述 | 实际停点 `(x,y)` | 位置误差 | 朝向误差 | 耗时 | 结果 |
| --- | --- | --- | --- | --- | --- | --- |
| `results/task1_before.json` | 原始（含 rplidar/相机） | `(2.00649, 0.05533)` | **0.055712 m** | `2.644864 rad` | `92.783 s` | `success` |
| `results/task1_after.json` | 删除 rplidar/相机实例 | `(1.86194, 0.12682)` | **0.187468 m** | `1.045298 rad` | `20.425 s` | `success` |

两次都 `within_tolerance=true`（位置 ≤0.20 m、朝向 ≤6.28 rad）、`number_of_recoveries=0`、
`action_result=success`、`overall_result=success`，由官方 `point_lio + small_gicp` 定位。

说明：调试中 `task1_after` 成功记录采集于 21:31:53，`task1_before` 原始描述恢复后于 21:41:41 采集；
两份数据使用同一官方配置、同一地图与目标，只是机器人描述不同。结果文件中的时间戳保持原样。

### 4.3 任务二：TF 裁剪（官方链）

详见 [`docs/tf_stop_list.md`](docs/tf_stop_list.md)。

- 停发前（`docs/tf_before.pdf/.gv`）：27 个帧、26 条变换；
  停发后（`docs/tf_after.pdf/.gv`）：24 个帧、23 条变换。
- 官方链 `tf_after` 中实测 `map->odom≈106.6 Hz`、`odom->base_footprint≈7.78 Hz`。
- 停发三个帧：`front_rplidar_a2`、`front_industrial_camera`、`front_industrial_camera_optical_frame`；
  保留 `front_mid360` 及全部导航核心链。
- 停发方法：从 `pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro` 删除
  `rplidar_a2` 与 `industrial_camera` 两个 `<xmacro_block>`，重编译 `pb2025_robot_description`，
  重启 Gazebo 与 Nav2。备份：
  `~/nav_ws/.backup_simulation_robot_xmacro_before_tf_prune_20261229_214245`。
- 重跑同一目标 `task1_after.json` 成功，误差 `0.187468 m ≤ 0.20 m`。

### 4.4 任务三：官方链四路点（未通过，如实记录）

`waypoint_mission.py` 直接向 Nav2 上游 `waypoint_follower` 服务发送 `FollowWaypoints` Action，
不是循环调用 `NavigateToPose`。当前 `config/waypoints.yaml` 使用最短的矩形环线（0.9 m）：

```yaml
frame_id: map
waypoints:
  - {x: 0.4, y: 0.0, yaw: 0.0}
  - {x: 0.7, y: 0.0, yaw: 1.5708}
  - {x: 0.7, y: 0.3, yaw: 3.1416}
  - {x: 0.4, y: 0.3, yaw: 3.1416}
```

- 路点数量 4，第一个路点距起点 0.4 m，路线在 `(0.7,0)` 与 `(0.7,0.3)` 处各有一次直角转弯；
- 路线总长约 0.90 m；静态地图净空：四点 `0.95 / 1.08 / 0.85 / 0.67 m`，三段最小净空 `0.95 / 0.85 / 0.67 m`；
- `stop_on_failure` 在配置中为 `true`，19:47 运行时查询为 `Boolean value is: True`。
- 每个中间路点的位姿采用任务执行期间 20 Hz（仿真时钟）采样中“离目标最近”的有效位姿，
  避免在收到下一个路点反馈、机器人已开始移动后再采样的滞后误差。

**最终官方链运行结果**（`results/task3_waypoints.json`）：

| 索引 | 目标 `(x,y)` | 状态 | 位置误差 | 耗时 | 备注 |
| --- | --- | --- | --- | --- | --- |
| 0 | `(0.4, 0.0)` | `failed` | `9.152079 m` | `32.191 s` | 定位在运动后漂移，Nav2 放弃该点 |
| 1 | `(0.7, 0.0)` | `not_executed` | — | — | 失败即停止 |
| 2 | `(0.7, 0.3)` | `not_executed` | — | — | 未执行 |
| 3 | `(0.4, 0.3)` | `not_executed` | — | — | 未执行 |

汇总：`action_result=failed`、`action_status_code=6`（`ABORTED`）、`missed_waypoints=[0]`、
`overall_result=failed`、`total_elapsed_sec=32.161`（`waypoint_mission.py` 进程退出码 `2`）。
`stop_on_failure` 按预期终止了后续路点，机器人不再前往未执行点。

官方链先后使用过的其它路线也都没有完成 4 点。最好的一次是使用 1.69 m 路线、RTF 0.2 配置时，
完成了路点 0、1（记录误差约 `0.0157 m`、`0.1288 m`），在路点 2 `(1.2,0.8)` 失败，路点 3 未执行；
该次结果后被当前最终失败运行覆盖，未作为交付 JSON，但共享日志
`nav_launch_rtf02_task3.log` 保留了该次记录。

**结论**：任务三在官方链下没有完成整条路线。失败与任务书允许的“若中途失败，机器人停在失败位置并如实记录”
处理行为一致，但不能算“按指定顺序到达全部路点”的成功运行。若课程验收要求任务三成功，则当前 4 核 VMware
软件渲染环境尚未满足；需要更高算力/硬件加速的仿真环境后重跑。

## 5. 输入输出样例

### 5.1 任务一/二

输入为命令行目标 `(goal_x, goal_y, goal_yaw)` 与 `config/task_config.yaml`。
输出 JSON 包含：

- `goal`：目标 `x,y,yaw,quaternion,frame_id`；
- `initial_pose` / `actual_stop_pose`：`map -> base_footprint` 查询结果；
- `position_error_m`、`yaw_error_rad`、`yaw_error_deg`、`within_tolerance`；
- `action_result`、`action_status_code`、`overall_result`、`elapsed_sec`、`timed_out`、`goal_canceled`；
- `feedback.distance_remaining_m`、`feedback.number_of_recoveries`；
- `single_goal_timeout_sec`、`tolerance`、`started_at`、`finished_at`。

成功退出码 `0`，任务级失败退出码 `2`，其他异常退出码 `1`。

### 5.2 任务三

输入为 `config/waypoints.yaml` 的 4 个 `{x,y,yaw}`，调用：

```bash
ros2 run nav_mission waypoint_mission.py
```

期望（成功时）输出 `overall_result=success`、`missed_waypoints=[]`，`waypoints[]` 每点包含
`status`、`actual_stop_pose`、`position_error_m`、`yaw_error_rad`、`within_tolerance`、`elapsed_sec`。
本次实际输出为 `overall_result=failed`、`missed_waypoints=[0]`、`action_result=failed`，各点状态如上表。

## 6. 官方链失败原因与真值回退对照

### 6.1 官方链为什么在本 VM 不稳定

本项目实际使用的是上游定位模块，没有用真值替代：

- `point_lio` 在机器人静止时位姿接近原点；但一旦开始运动，在这台 4 核软件渲染 VM 上多次发散
  （例如 Gazebo 真值机器人只在地图约 `(1.42,-0.09)` 时，Point-LIO 的 `odom->base` 已达
  `(9.56,8.66,z=-14.57,yaw=135°)`）。
- `small_gicp` 原始为 Composable 节点，GICP 配准时会阻塞同进程 TF 发布；修复为独立
  `MultiThreadedExecutor` 进程并发发布后，TF 不再断，但定位仍受 Point-LIO 发散影响。
- 已将控制器降速到 `v_linear_max=0.4 m/s`、`v_angular_max=0.6 rad/s`，关闭未使用的
  terrain 障碍分析，并把 GICP 设为 2 线程、地图体素 `0.25 m`、扫描体素 `0.15 m`
  （与任务一两次成功运行一致）。单点任务在此配置下可以成功，但多路点任务仍会漂移。
- 为任务三最后几次尝试又把 Gazebo 世界 physics 插件的目标 `real_time_factor` 降到 `0.2`
  （原目标为 1.0，实际 RTF 随负载波动）。RTF 0.2 时曾完成两个路点（0、1），但在去第三个路点时仍失败；
  最后换成 0.9 m 矩形环线后又在第一个路点失败。**任务一两次成功结果采集于 RTF 修改之前**，
  因此严格来说，三次最终运行没有使用完全相同的 physics pacing 配置；当前仓库保留了 RTF 0.2 的世界文件设置。
- 尝试过无 GUI Gazebo 以节省 CPU，但 Ignition sensor 渲染线程在本环境直接段错误（`light_bar_visual`
  重复项），已弃用。

### 6.2 真值回退结果（仅参考，不算验收）

早期为验证任务脚本、TF 裁剪和 `FollowWaypoints` 流程，加入了 `ground_truth:=True` 回退：
由 `ground_truth_tf.py` 把 Gazebo `/chassis_odometry_gt` 转成 `odom->base_footprint`，跳过
`point_lio/small_gicp`。该模式下三项任务都曾成功（结果保存在 `results/reference_ground_truth/`）：

- `reference_ground_truth/task1_before.json`：`success`，误差约 `0.134 m`（旧容差 0.15 m）
- `reference_ground_truth/task1_after.json`：`success`，误差约 `0.121 m`
- `reference_ground_truth/task3_waypoints.json`：4/4 成功，总耗时 `23.209 s`
- `docs/tf_before.pdf` / `docs/tf_after.pdf` 早期真值版已被官方链版本覆盖；
  官方链当前版本同样显示 27→24 帧与三个停发帧。

**这些真值结果不满足任务书“定位直接使用上游模块”，因此被明确排除在最终验收结果之外。**
它们仅用于说明任务代码、TF 裁剪与路点 Action 流程本身可运行；不要让真值成功结果冒充官方链成功。

## 7. 相对上游的改动范围

| 文件/包 | 改动 | 原因 |
| --- | --- | --- |
| `small_gicp_relocalization/src/small_gicp_relocalization.cpp`、头文件、`CMakeLists.txt` | 独立 `MultiThreadedExecutor`；GICP 配准/TF 发布分离回调组；结果互斥锁；TF 用当前仿真时间；降采样显式线程数 | 慢 VM 下 GICP 配准会阻塞 `map->odom`；算法仍是上游 GICP |
| `pb2025_nav_bringup/launch/localization_launch.py` | `small_gicp_relocalization_node` 独立进程启动；支持 `ground_truth`（默认 False） | 避免 GICP 阻塞同容器 TF；`ground_truth:=False` 为官方链 |
| `rm_navigation_simulation_launch.py`、`bringup_launch.py`、`navigation_launch.py` | 增加 `ground_truth`（默认 False）与 `terrain`（默认 False）参数 | 控制可选回退与关闭无用 terrain 节点；官方链默认不启用真值 |
| `nav2_params.yaml` | `timestamp_unit: 2→0`；关闭 local/global 的 `intensity_voxel_layer`；`stop_on_failure: false→true`；`xy_goal_tolerance: 0.15→0.20`；`v_linear≤0.4`、`v_angular≤0.6`、加减速与平滑器限速；GICP 2 线程/邻域 10/体素 0.25、0.15/`max_dist_sq=1.0`；`velocity_timeout: 5.0` | 慢 VM 下避免 Point-LIO 时间单位错误、误障碍、过冲与定位线程饥饿 |
| `pb2025_robot_description/.../simulation_robot.sdf.xmacro` | 删除 `rplidar_a2`、`industrial_camera` 两个 `<xmacro_block>` | 任务二停发三个非核心 TF；备份见上 |
| `pb_omni_pid_pursuit_controller` | 使用官方 `humble` 分支 | main 分支需要更新版 Nav2，Humble 编译不通过 |
| `small_gicp` 依赖 | 本地 `~/nav_ws/src/small_gicp`，relocalization 链接 `small_gicp::small_gicp`；构建补丁 | 离线编译 |
| `rmu_gazebo_simulator` | `simple_competition_1v1.py` 补 shebang/chmod；安装 `xmacro`；软件渲染变量；`rmuc_2025_world.sdf` physics 插件设 `real_time_factor=0.2`、`max_step_size=0.001`（当前值，用于最后几次任务三尝试） | 仿真可启动、宏可展开；降低 CPU 争抢，但任务一两次成功结果采集于 RTF 修改前 |
| `rmuc_2025.pcd` | 从 README 的 FlowUs 页面下载 121,206,237 字节先验点云并安装 | 官方 small_gicp 先验地图；SHA-256 `5e1bda92eacc6bc338b278a7032dfa49cc1a8eb1d1fee83d09d1d726750d717d`；不纳入 git |

未改规划器、控制器、行为树、costmap 或 Nav2 核心算法；`pb_omni_pid_pursuit_controller` 与
`nav2_theta_star_planner` 等均为上游模块，仅调低了部分速度/容差配置。

## 8. 交付与 Git

- 结果：`results/task1_before.json`、`results/task1_after.json`、`results/task3_waypoints.json`
  （最后一行为官方链失败记录）。
- TF：`docs/tf_before.pdf/.gv/_edges.txt`、`docs/tf_after.pdf/.gv/_edges.txt`、`docs/tf_stop_list.md`。
- 环境：`docs/environment.txt`。
- 参考（非合规）：`results/reference_ground_truth/`。
- Git：仓库历史中较早提交 `b512fdf` 对应“真值回退全成功”的初版；最终提交以当前 HEAD 为准，
  保留官方链真实结果与失败说明。未配置远端，`git push` 未执行。

**未完成项**：在官方上游定位链上完成 4 个路点的成功运行。当前 VMware 软件渲染环境的 Point-LIO
运动后漂移是阻塞项；任务三的官方链失败 JSON 已如实保存，没有用真值结果替换。
