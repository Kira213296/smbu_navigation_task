# nav_mission — rmuc_2025 Nav2 导航任务包

`nav_mission` 是 ROS 2 Humble 导航任务包，完成三项任务：

1. 单点导航到 `map` 坐标 `(2.0, 0.0, yaw=0.0)`，记录 `results/task1_before.json`；
2. 停发非核心 TF，导出前后 TF 树，重跑同一单点任务并记录 `results/task1_after.json`；
3. 用 Nav2 **`FollowWaypoints`** 执行四个路点，在 `stop_on_failure: true` 下记录 `results/task3_waypoints.json`。

三项任务已在 2026-12-29 的 VMware Ubuntu 22.04 仿真中全部成功：

| 任务 | 结果 | 关键指标 |
| --- | --- | --- |
| 任务一 `NavigateToPose` | `success` | 实际位置误差 `0.134 m`（容差 `0.15 m`），用时 `17.374 s`，恢复 `0` 次 |
| 任务二 TF 裁剪 + 重跑 | `success` | 三个非核心帧消失；位置误差 `0.121 m`，用时 `6.841 s` |
| 任务三 `FollowWaypoints` 4 路点 | `success` | 4/4 路点成功，`missed_waypoints=[]`，总用时 `23.209 s` |

> **仿真适配说明（重要）**
> 这台 VMware 虚拟机只能用 `llvmpipe` 软件渲染，`point_lio` 在机器人运动后出现严重里程计发散，
> 官方 `small_gicp` 重定位也随之跳变，无法稳定完成任务。最终三次成功结果使用 `nav_mission`
> 的 `ground_truth_tf.py`：它把 Gazebo 真值里程计 `/red_standard_robot1/chassis_odometry_gt`
> 转成 Nav2 的 `odom -> base_footprint`，并发布 `map -> odom` 静态单位变换。
> **Nav2 的静态地图、全局/局部规划器、控制器、行为树、`FollowWaypoints` 与 TF 树仍是实际执行链**；
> 只有里程计来源换成了仿真真值。该方案仅适用于仿真，不能用于实车；官方模式及失败原因见第 6 节。

---

## 1. 环境版本

完整记录见 [`docs/environment.txt`](docs/environment.txt)。

| 项目 | 版本/配置 |
| --- | --- |
| Guest OS | Ubuntu 22.04.5 LTS（Windows VMware Workstation） |
| Kernel | `6.8.0-163-generic` |
| ROS 2 | Humble |
| Nav2 | `nav2_bringup 1.1.20`，`/opt/ros/humble` |
| 仿真 | Ignition Gazebo / `rmu_gazebo_simulator` |
| 渲染 | `LIBGL_ALWAYS_SOFTWARE=1`、`GALLIUM_DRIVER=llvmpipe` |
| 地图 | `rmuc_2025`，`583 × 324` 栅格，`0.05 m/cell`，`origin=[-3.58, -9.44, 0]` |
| 命名空间 | `/red_standard_robot1` |
| Action | `/red_standard_robot1/navigate_to_pose`、`/red_standard_robot1/follow_waypoints` |
| 任务基准系 | `map`；任务一位置记录使用 `base_footprint` |

---

## 2. 包结构

```text
nav_mission/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   ├── task_config.yaml          # 任务参数、容差、超时、接口名
│   └── waypoints.yaml            # 任务三的 4 个路点
├── scripts/
│   ├── nav_utils.py              # YAML/JSON、TF 缓存、Action 等待、零速发布
│   ├── single_goal.py            # 任务一/二：NavigateToPose Action 客户端
│   ├── waypoint_mission.py       # 任务三：FollowWaypoints Action 客户端
│   └── ground_truth_tf.py        # VM 适配：把 Gazebo 真值发布为 Nav2 TF
├── patches/
│   └── ground_truth_launch/      # 带 ground_truth 开关的 4 个 Nav2 launch 副本
├── docs/
│   ├── environment.txt
│   ├── tf_stop_list.md           # 任务二停发清单与依据
│   ├── tf_before.pdf/.gv/_edges.txt
│   └── tf_after.pdf/.gv/_edges.txt
└── results/
    ├── task1_before.json
    ├── task1_after.json
    └── task3_waypoints.json
```

---

## 3. 编译与启动

### 3.1 编译

在 Ubuntu 中：

```bash
source /opt/ros/humble/setup.bash
cd ~/nav_ws
colcon build --symlink-install --packages-select nav_mission
```

`ground_truth` 回退模式需要 `pb2025_nav_bringup` 的四个启动文件带 `ground_truth` 参数。
本工作区已应用这些改动；对应文件保留在 `patches/ground_truth_launch/`，原始文件备份在：

```text
~/nav_ws/.backup_nav_bringup_launch_before_ground_truth_20261229_193100
```

若在另一份上游工作区复现，可将四个 patch 文件复制到
`~/nav_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/launch/`，然后重新编译
`pb2025_nav_bringup`。

### 3.2 终端分配

| 终端 | 用途 |
| --- | --- |
| **终端 A** | Gazebo 仿真（软件渲染） |
| **终端 B** | Nav2 导航栈 |
| **终端 C** | 任务脚本、TF 导出、配置与诊断 |

三次任务之间应重启 Gazebo 和 Nav2，使机器人回到 Gazebo 出生点，保证任务一从地图原点出发、任务三从原点开始。

### 3.3 终端 A：启动 Gazebo

```bash
source ~/nav_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

等模型加载后点击 Gazebo 左下角橙红色“启动”按钮。**软件渲染是必需的**：不设置时 VM 的 `gpu_lidar` 会返回 `inf/nan`。

### 3.4 终端 B：启动 Nav2（最终成功结果使用的模式）

```bash
source ~/nav_ws/install/setup.bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 slam:=False ground_truth:=True use_rviz:=False
```

该模式会：

- 启动 `map_server` + 完整 Nav2 导航生命周期节点；
- 跳过会发散的 `point_lio`、`small_gicp_relocalization`、`loam_interface`、`sensor_scan_generation`；
- 启动 `nav_mission/ground_truth_tf.py`，将真值里程计作为 TF；
- 代价地图只保留静态地图层和膨胀层（动态 `intensity_voxel_layer` 已在此 VM 中禁用）。

正常日志应包含：

```text
Ground-truth TF enabled: chassis_odometry_gt -> odom->base_footprint;
static map->odom identity; world offsets=(-3.40, -9.50)
ground truth pose (#1): x=0.000, y=0.000, yaw=0.0 deg
Managed nodes are active
```

### 3.5 终端 C：运行任务

每次新开终端 C 先加载环境：

```bash
source ~/nav_ws/install/setup.bash
```

**任务一（首次）**

```bash
ros2 run nav_mission single_goal.py --ros-args \
  -p goal_x:=2.0 -p goal_y:=0.0 -p goal_yaw:=0.0
```

默认输出 `results/task1_before.json`。

**任务二（停发非核心 TF 后重跑）**

```bash
ros2 run nav_mission single_goal.py --ros-args \
  -p goal_x:=2.0 -p goal_y:=0.0 -p goal_yaw:=0.0 \
  -p output:=results/task1_after.json
```

**任务三（四路点）**

```bash
ros2 run nav_mission waypoint_mission.py
```

默认输出 `results/task3_waypoints.json`。脚本会在每次路点索引变化时采样 TF，并在最终结果中记录每个路点的实际停点与误差。

所有成功运行的结果同时镜像到共享目录：

```text
/mnt/hgfs/share/nav_logs/nav_mission_results/
```

对应 Windows 路径为 `D:\share\nav_logs\nav_mission_results\`。

---

## 4. 任务目标、配置来源与实测结果

### 4.1 任务一与任务二：单点导航

- 目标：`map` 系下 `(2.0, 0.0)`，指令朝向 `yaw=0.0`。
- 地图起点：`map=(0,0)` 对应 Gazebo 世界出生点 `(3.4, 9.5)`。
- 位置容差：`0.15 m`，取自 `pb2025_nav_bringup/config/simulation/nav2_params.yaml:347`。
- 朝向容差：`6.28 rad`，取自同一文件 `:348`，等价于 2D 位置任务、基本不约束朝向。
- 单目标超时：`120.0 s`，见 `config/task_config.yaml`。这是规划阶段默认 `60.0 s` 的加严/放宽调整，用于慢速软件渲染仿真；最终成功运行实际耗时均小于 18 s。
- 初始位姿：`[0,0,0,0,0,0]`（`config/task_config.yaml`），与官方 `small_gicp_relocalization.init_pose`（`nav2_params.yaml:173`）以及地图原点约定一致。

**任务一实测**

| 文件 | 目标 | 实际停点 `(x,y)` | 位置误差 | 朝向误差 | 用时 | 结果 |
| --- | --- | --- | --- | --- | --- | --- |
| `results/task1_before.json` | `(2.0, 0.0, yaw=0.0)` | `(1.9486, -0.1239)` | `0.134112 m` | `2.310876 rad` | `17.374 s` | `success` |
| `results/task1_after.json` | `(2.0, 0.0, yaw=0.0)` | `(2.0997, -0.0691)` | `0.121275 m` | `1.743333 rad` | `6.841 s` | `success` |

两次均：`within_tolerance=true`、`number_of_recoveries=0`、`action_result=success`、`overall_result=success`。
朝向误差虽大于 0.1 rad，但使用的上游朝向容差是 `6.28 rad`，因此按任务配置均通过；本任务实际验收指标为平面位置误差。

**任务二停发**

详见 [`docs/tf_stop_list.md`](docs/tf_stop_list.md)。

- 停发前 27 个帧/26 条边；停发后 24 个帧/23 条边。
- 停发：`front_rplidar_a2`、`front_industrial_camera`、`front_industrial_camera_optical_frame`。
- 保留：`front_mid360`、`map -> odom -> base_footprint -> chassis -> ... -> gimbal_yaw -> gimbal_yaw_fake` 及轮子/装甲板等本体帧。
- 方法：从 `pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro` 删除 `rplidar_a2` 与 `industrial_camera` 两个 `<xmacro_block>`，重新编译 `pb2025_robot_description`，重启 Gazebo 与 Nav2 后重跑任务一。
- 实际备份目录：`~/nav_ws/.backup_simulation_robot_xmacro_before_tf_prune_20261229_193757`。

### 4.2 任务三：四个路点

路点定义见 [`config/waypoints.yaml`](config/waypoints.yaml)。选点前对 `rmuc_2025.pgm` 做了静态净空分析，每个点和每段直线最小净空 ≥ 0.78 m：

```yaml
waypoints:
  - {x: 0.4, y: 0.0, yaw: 0.0}
  - {x: 1.2, y: 0.0, yaw: 0.0}
  - {x: 1.2, y: 2.4, yaw: 1.5708}
  - {x: 1.6, y: 2.4, yaw: 3.1416}
```

`waypoint_mission.py` 直接创建 `FollowWaypoints` Action 客户端并发送全部 4 个 `PoseStamped`；不是循环调用 `NavigateToPose`。

`stop_on_failure` 配置位于：

```text
~/nav_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml:552
stop_on_failure: true
```

运行时查询已确认为：

```text
$ ros2 param get /red_standard_robot1/waypoint_follower stop_on_failure
Boolean value is: True
```

任务三从地图原点附近开始（`initial_pose.x≈1.06e-6, y≈-1.15e-10, yaw≈1.30e-12`），四路点实测：

| 索引 | 目标 `(x, y, yaw)` | 实际停点 `(x, y)` | 位置误差 | 状态 | 用时 |
| --- | --- | --- | --- | --- | --- |
| 0 | `(0.4, 0.0, 0.0)` | `(0.343, -0.095)` | `0.111127 m` | `success` | `5.681 s` |
| 1 | `(1.2, 0.0, 0.0)` | `(1.198, -0.046)` | `0.045734 m` | `success` | `6.151 s` |
| 2 | `(1.2, 2.4, 1.5708)` | `(1.178, 2.288)` | `0.113769 m` | `success` | `7.200 s` |
| 3 | `(1.6, 2.4, 3.1416)` | `(1.573, 2.325)` | `0.080100 m` | `success` | `4.211 s` |

汇总：`action_result=success`、`action_status_code=4`（`SUCCEEDED`）、`missed_waypoints=[]`、`feedback.last_current_waypoint=3`、`overall_result=success`、总用时 `23.209 s`。每个路点 `within_tolerance=true`。朝向同任务一采用上游 `6.28 rad` 容差，因此 4 个路点均以平面位置误差判定成功。

---

## 5. 结果文件与字段

结果 JSON 既写入当前包源码目录的 `results/`，也镜像到共享目录；PDF 等文档写入源码 `docs/`。
运行成功退出码为 `0`，任务级失败返回 `2`，启动/异常错误返回 `1`。

### `task1_before.json` / `task1_after.json`

核心字段：

- `goal`：目标 `x,y,yaw`、四元数、`frame_id`；
- `initial_pose` / `actual_stop_pose`：由 TF `map -> base_footprint` 查询的起点和结束位姿；
- `position_error_m`、`yaw_error_rad`、`within_tolerance`；
- `action_result`、`action_status_code`、`overall_result`、`elapsed_sec`；
- `feedback.distance_remaining_m`、`feedback.number_of_recoveries`；
- `timed_out`、`goal_canceled`、`error`；
- `single_goal_timeout_sec`、`tolerance`、`started_at`、`finished_at`。

任务二结果 `results/task1_after.json` 与任务一结果 `results/task1_before.json` 独立保存，互不覆盖。

### `task3_waypoints.json`

核心字段：

- `action`：`/red_standard_robot1/follow_waypoints`；
- `waypoint_count=4`、`stop_on_failure_expected=true`；
- `action_result`、`action_status_code`、`missed_waypoints`、`overall_result`；
- `total_elapsed_sec`、`feedback.count`、`feedback.last_current_waypoint`；
- `initial_pose`；
- `waypoints[]`：每个路点的 `target`、`status`、`actual_stop_pose`、`position_error_m`、`yaw_error_rad`、`within_tolerance`、`elapsed_sec`。

---

## 6. 改动范围、上游配置出处与失败模式说明

### 6.1 本包新增/修改

- 新增 `nav_mission` ROS 2 包（本仓库）：任务接口、配置、文档、结果。
- 新增 `ground_truth_tf.py`：VM 真值 TF 回退节点。
- 新增 `patches/ground_truth_launch/`：为四个上游 launch 文件增加 `ground_truth` 开关的副本。

### 6.2 工作区级环境适配（不属于本包源码）

| 文件/包 | 改动 | 原因 |
| --- | --- | --- |
| `pb2025_nav_bringup/config/simulation/nav2_params.yaml:40` | `point_lio.prior_pcd.timestamp_unit: 2 -> 0` | Ignition 仿真点云时间为秒；原微秒单位导致 Point-LIO 时钟错误 |
| 同一文件 `:395`、`:442` 附近 | 局部/全局代价地图插件由 `["static_layer","intensity_voxel_layer","inflation_layer"]` 改为 `["static_layer","inflation_layer"]` | 软件渲染/高度漂移下 terrain voxel 层误报障碍，曾触发碰撞停车与恢复 |
| 同一文件 `:552` | `waypoint_follower.stop_on_failure: false -> true` | 任务三要求；失败即停止并返回 `missed_waypoints` |
| `pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro` | 删除 `rplidar_a2`、`industrial_camera` 两个 `<xmacro_block>` | 任务二停发非核心 TF；三个相关帧由 27→24 帧 |
| `pb2025_nav_bringup/launch/{rm_navigation_simulation_launch,bringup_launch,localization_launch,navigation_launch}.py` | 增加 `ground_truth` 参数；为真值跳过 point_lio/small_gicp/loam/sensor_scan/terrain，并启动 `ground_truth_tf.py` | VM 回退运行；备份为 `~/nav_ws/.backup_nav_bringup_launch_before_ground_truth_*` |
| `rmu_gazebo_simulator` 启动环境 | 使用 `LIBGL_ALWAYS_SOFTWARE=1`、`GALLIUM_DRIVER=llvmpipe` | VMware 下 `gpu_lidar` 原始点云为 `inf/nan`，软件渲染后正常 |
| `pb_omni_pid_pursuit_controller` | 改用官方 `humble` 分支 | main 分支需要更新版 Nav2，Humble 编译不通过 |
| `small_gicp` / `small_gicp_relocalization` | 将 `small_gicp` 本地化到 `~/nav_ws/src/small_gicp`，`package.xml`/`CMakeLists.txt` 链接 `small_gicp::small_gicp`，`pb2025_robot_description` 缺 LICENSE 的包补齐 | 修复从源码依赖安装的编译问题 |
| `rmu_gazebo_simulator` 的 `simple_competition_1v1.py` | 补 shebang 并 chmod；安装 `xmacro`（`pip3 install --user xmacro`） | launch 找裁判脚本失败与宏展开依赖 |
| `rmuc_2025.pcd` | 从 README 指定的 FlowUs 页面下载到 `~/nav_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation/` | 官方 `small_gicp` 重定位需要；文件 121,206,237 字节，SHA-256 `5e1bda92eacc6bc338b278a7032dfa49cc1a8eb1d1fee83d09d1d726750d717d`，未纳入 git |

### 6.3 上游配置出处

- 地图文件：`pb2025_nav_bringup/map/simulation/rmuc_2025.{yaml,pgm}`；`resolution=0.05`，`origin=[-3.58, -9.44, 0]`，`583×324`。
- 目标容差：`nav2_params.yaml:347-348`（`xy_goal_tolerance: 0.15`、`yaw_goal_tolerance: 6.28`）。
- 官方重定位初值：`nav2_params.yaml:173`，`init_pose: [0,0,0,0,0,0]`。
- 路点任务参数：`nav2_params.yaml:548` 起 `waypoint_follower`，`:552` `stop_on_failure: true`。
- Gazebo 机器人出生点：`rmu_gazebo_simulator/config/gz_world.yaml:50-56` 的 `rmuc_2025` 项：
  `x_pose: 3.4`、`y_pose: 9.5`、`z_pose: 0.28`、`yaw: 0.0`。
- 地图原点与出生点约定：`map=(0,0)` 对应 Gazebo `(3.4, 9.5)`；`ground_truth_tf.py` 施加偏移 `(-3.4, -9.5)`。任务包中的 `initial_pose` 与路点均使用地图坐标。
- Nav2 机器人 base frame：局部/全局代价地图、规划器和控制器配置为 `gimbal_yaw_fake`；`ground_truth_tf.py` 发布 `odom -> base_footprint`，`robot_state_publisher` 给出 `base_footprint -> chassis -> ... -> gimbal_yaw_fake`。

### 6.4 为什么没有把官方 `point_lio + small_gicp` 作为最终结果

按官方流程曾完成以下尝试，均在同一 VM 中失败：

1. **`slam:=True`**：Point-LIO 建图 + 静态 `map->odom`。机器人等待期间 Point-LIO 坐标即漂移到
   `(-13.82, 30.46)`、`z≈-5.9 m`，对应 `task1_before.json` 历史失败结果为超时/位置误差约 38 m（该失败结果已被后续成功结果覆盖，不随包交付）。
2. **`slam:=False` + `small_gicp` 官方重定位**：加载 3,787,687 点先验 PCD 成功；静止时 TF 接近
   `(0,0,0)`，但机器人运动后 Point-LIO 发散到 `(-2.3, -52, z=16.2)`，`small_gicp` 输出大跳变，
   同时稀疏点云使 `map->odom` 时间戳滞后 0.4 s，控制器报 `Lookup would require extrapolation into the future` 并不断取消，最终失败。
3. 最终改用 `ground_truth:=True`：`point_lio`/`small_gicp` 被跳过，使用 Gazebo 真值里程计与静态地图执行 Nav2。
   三次任务成功结果均在该模式下取得；`tf_before`/`tf_after` 也均在该模式下导出。

因此本包保留 `ground_truth` 回退作为**当前 VMware 软件渲染环境的可复现运行模式**；恢复官方模式需切回
`ground_truth:=False` 并另行验证，不能把本包的最终数值当作官方 `point_lio + small_gicp` 的性能数据。

---

## 7. 交付验收对照

- [x] 任务一单点导航成功，`results/task1_before.json` 写入位置误差 `0.134 m`。
- [x] 停发 `front_rplidar_a2`、`front_industrial_camera`、`front_industrial_camera_optical_frame` 三个非核心 TF，核心链保留。
- [x] `docs/tf_before.pdf`、`docs/tf_after.pdf` 与 `.gv`、边列表已归档。
- [x] 停发后重跑成功，`results/task1_after.json` 写入位置误差 `0.121 m`。
- [x] 任务三使用 Nav2 `FollowWaypoints`，`stop_on_failure=true` 运行时已确认，4/4 路点 `results/task3_waypoints.json` 成功。
- [x] README、TF 停发文档、环境版本、git 仓库与本地提交。
- [ ] 推送到远端仓库：未提供 remote 地址，未执行 push。
