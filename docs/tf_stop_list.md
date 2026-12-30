# 任务二：TF 树审计与非核心 TF 停发清单

本文记录 `rmuc_2025` 仿真中任务二的**官方上游定位链**（`ground_truth:=False`）实际 TF 导出、停发对象、导航各模块使用的坐标系以及停发后重跑结果。

导出的原始文件均在本目录：

- 停发前：`tf_before.pdf`、`tf_before.gv`、`tf_before_edges.txt`
- 停发后：`tf_after.pdf`、`tf_after.gv`、`tf_after_edges.txt`

## 1. 导出条件与证据

两次导出均使用 `tf2_tools view_frames` 监听 5 秒，并显式重映射到机器人命名空间：

```bash
ros2 run tf2_tools view_frames --ros-args \
  -r /tf:=/red_standard_robot1/tf \
  -r /tf_static:=/red_standard_robot1/tf_static
```

最终运行模式为上游官方定位：`slam:=False ground_truth:=False terrain:=False`，即
`point_lio` 提供里程计，`loam_interface` / `sensor_scan_generation` 发布 `odom -> base_footprint`，
`small_gicp_relocalization` 发布 `map -> odom`；不是 Gazebo 真值。

| 导出 | 时间（CST） | 坐标系数 | 边数/变换数 | 证据文件 |
| --- | --- | --- | --- | --- |
| 停发前（原始机器人描述） | 2026-12-30 17:22:41 | 27 | 26 | `tf_before.pdf/.gv/_edges.txt` |
| 停发后（删除相机与 2D 雷达实例） | 2026-12-30 17:27:11 | 24 | 23 | `tf_after.pdf/.gv/_edges.txt` |

停发后官方定位的动态发布频率（`tf_after.gv` 标注）：

- `map -> odom`：停发前约 **101.4 Hz**，停发后约 **53.2 Hz**（`small_gicp_relocalization`，随 GICP 负载波动）
- `odom -> base_footprint`：停发前约 **10.0 Hz**，停发后约 **7.2 Hz**（`sensor_scan_generation` + `loam_interface`）
- `gimbal_yaw -> gimbal_yaw_fake`：停发前约 **157.5 Hz**，停发后约 **115.2 Hz**（`fake_vel_transform`）
- 其余固定关节由 `robot_state_publisher` 发布（`view_frames` 对静态/固定变换显示 10000 的汇总值）

## 2. 导航实际查询的坐标变换与各模块坐标系

### 2.1 定位输出

- `small_gicp_relocalization` 通过 GICP 配准先验 PCD 与 `registered_scan`，输出 **`map -> odom`**。
- `point_lio` 输出 `camera_init -> body` 的里程计 `aft_mapped_to_init` 与 `cloud_registered`；
  `loam_interface` 将其变换到 `odom`，`sensor_scan_generation` 再生成 **`odom -> base_footprint`**
  （并通过机器人描述得到 `base_footprint -> chassis -> ... -> gimbal_yaw_fake`）。
- 导航实际查询的机器人位姿链为：`map -> odom -> base_footprint -> chassis -> ... -> gimbal_yaw_fake`。

### 2.2 代价地图

配置位于 `pb2025_nav_bringup/config/simulation/nav2_params.yaml`：

| 模块 | `global_frame` | `robot_base_frame` | 配置行 |
| --- | --- | --- | --- |
| `local_costmap` | `odom` | `gimbal_yaw_fake` | `:388-389` |
| `global_costmap` | `map` | `gimbal_yaw_fake` | `:438-439` |

因此局部代价地图需要 `odom -> gimbal_yaw_fake`，全局代价地图需要 `map -> gimbal_yaw_fake`。
`local_costmap` 的静态层还会从全局 `map` 栅格读取静态障碍并通过 TF 对齐到 `odom`。

### 2.3 规划器

`planner_server` 在 `nav2_params.yaml:536-537` 配置：

```yaml
global_frame: map
robot_base_frame: gimbal_yaw_fake
```

它使用 `GridBased`（`nav2_theta_star_planner`）在 `map` 坐标系中从机器人当前 `gimbal_yaw_fake`
位置规划到 `map` 下的目标点，需要 `map <-> odom <-> gimbal_yaw_fake` 全链可用。

### 2.4 控制器

`controller_server`（`nav2_params.yaml:328` 起）使用 `odom_topic: odometry`（小车速度反馈），
跟随 `planner_server` 给出的 `map` 系路径；其局部代价地图与里程计参考系为 `odom`，
目标检查器在 `nav2_params.yaml:347-348` 使用：

```yaml
xy_goal_tolerance: 0.20   # 本项目为慢速软件渲染 VM 从上游 0.15 调整
yaw_goal_tolerance: 6.28
```

控制器执行时需要：

- `map -> odom`（将全局路径/机器人位姿转到 `map` 或从 `map` 转到局部 `odom`）
- `odom -> base_footprint`（机器人本体位姿）
- `base_footprint -> chassis -> ... -> gimbal_yaw_fake`（实际控制基座）
- `gimbal_yaw -> gimbal_yaw_fake`（`fake_vel_transform` 的转向补偿）

因此以下变换**不可停发**：`map->odom`、`odom->base_footprint`、机器人本体/云台运动学链、
`gimbal_yaw->gimbal_yaw_fake`、`chassis->front_mid360`（主 3D 雷达，官方定位需要）。

### 2.5 停发前后边数差异

停发前（`tf_before_edges.txt`）包含 26 条变换；停发后（`tf_after_edges.txt`）包含 23 条，
差值恰好是以下三条；其余 23 条（含 `front_mid360`、`gimbal_yaw_fake`、轮子、装甲板等）完全保留。

## 3. 已停发的非核心 TF

在 `pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro` 的 `simulation_robot` 模型中，
删除 `rplidar_a2` 和 `industrial_camera` 两个 `<xmacro_block>` 实例。两者不再生成进机器人 SDF/URDF，
因此 `robot_state_publisher` 不再发布对应三个坐标系。

| 停发前的父 -> 子变换 | 来源 | 处理 | 可在任务一停发的依据 |
| --- | --- | --- | --- |
| `chassis -> front_rplidar_a2` | `rplidar_a2` 宏 | 删除整个传感器实例 | 2D 辅助雷达；官方定位用 `front_mid360`，Nav2 静态/膨胀代价地图也不订阅该帧，任务一全链不查询它 |
| `gimbal_pitch -> front_industrial_camera` | `industrial_camera` 宏 | 删除整个传感器实例 | 工业相机仅用于图像；导航代价地图已禁用动态体素层，不消费该帧 |
| `front_industrial_camera -> front_industrial_camera_optical_frame` | `industrial_camera` 宏 | 随相机实例一起删除 | 相机光学坐标系，仅用于相机内参/图像，与规划控制无关 |

停发脚本执行结果（原始描述已备份）：

```text
Backup: /home/kira/nav_ws/.backup_simulation_robot_xmacro_before_tf_prune_20261230_172518
Removed xmacro_block rplidar_a2: 1
Removed xmacro_block industrial_camera: 1
frame front_rplidar_a2: absent
frame front_industrial_camera: absent
frame front_industrial_camera_optical_frame: absent
core frame base_footprint: present
core frame chassis: present
core frame gimbal_yaw: present
core frame gimbal_pitch: present
URDF frame validation passed.
```

停发后的 `tf_after_edges.txt` 中也检索不到 `front_rplidar_a2` 与 `front_industrial_camera`。
完整的停发前备份位于 Ubuntu：
`~/nav_ws/.backup_simulation_robot_xmacro_before_tf_prune_20261230_172518`。

## 4. 停发后重跑结果（同一目标点）

使用官方定位链、停发后描述，从地图原点附近重新启动并发送与任务一相同的目标 `(2.0, 0.0, yaw=0.0)`：

```bash
ros2 run nav_mission single_goal.py --ros-args \
  -p goal_x:=2.0 -p goal_y:=0.0 -p goal_yaw:=0.0 \
  -p output:=results/task1_after.json
```

结果见 `results/task1_after.json`：

- `action_result`: `success`，`overall_result`: `success`
- 实际停点：`(2.05594, 0.04558)`，位置误差 **0.072160 m**（容差 0.20 m）
- 朝向误差：0.660134 rad（配置容差 6.28 rad）
- 用时：13.218 s，恢复次数：0
- 初始位姿接近 `map=(0,0,yaw≈0)`（与停发前任务一使用同一地图原点与目标）

任务二“停发前后树差异”与“停发后同目标重跑成功”均有官方链证据。最终三次任务均在
8 vCPU、软件渲染、RTF 0.2、GICP 2 线程的同一套配置下完成；任务三 `FollowWaypoints` 4/4 成功，
误差均 ≤0.20 m（见 `results/task3_waypoints.json` 与 README 第 4.4 节）。
