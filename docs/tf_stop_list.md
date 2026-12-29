# 任务二：TF 树审计与非核心 TF 停发清单

本文记录 `rmuc_2025` 仿真中任务二的实际 TF 导出、停发对象、核心链保留依据以及重跑结果。
导出的原始文件均在本目录：

- 停发前：`tf_before.pdf`、`tf_before.gv`、`tf_before_edges.txt`
- 停发后：`tf_after.pdf`、`tf_after.gv`、`tf_after_edges.txt`

## 1. 导出条件

两次导出都使用 `tf2_tools view_frames`，监听 5 秒，并显式重映射到机器人命名空间：

```bash
ros2 run tf2_tools view_frames --ros-args \
  -r /tf:=/red_standard_robot1/tf \
  -r /tf_static:=/red_standard_robot1/tf_static
```

最终运行环境使用 `nav_mission` 的 VM 真值回退模式（`ground_truth:=True`）：`map -> odom` 为单位静态变换，
`odom -> base_footprint` 来自 Gazebo 真值 `/red_standard_robot1/chassis_odometry_gt`。

- `tf_before` 导出时间：2026-12-29 19:35:02 CST（移除传感器前，任务一已成功）
- `tf_after` 导出时间：2026-12-29 19:40:01 CST（移除传感器并重启 Gazebo、Nav2 后）
- 节点数/边数：停发前 **27 个坐标系、26 条边**；停发后 **24 个坐标系、23 条边**

## 2. 已停发的非核心 TF

在 `pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro` 的 `simulation_robot` 模型中，
删除了 `rplidar_a2` 和 `industrial_camera` 两个 `<xmacro_block>` 实例。两者不再被生成进机器人 SDF/URDF，
因此 Gazebo 不再生成对应传感器，`robot_state_publisher` 也不再发布对应链接的 TF。

| 停发前的父 -> 子变换 | 来源 | 处理 | 停发依据 |
| --- | --- | --- | --- |
| `chassis -> front_rplidar_a2` | `rplidar_a2` 宏 | 删除整个传感器实例 | 2D 辅助雷达；导航、控制、TF 链均不消费该帧 |
| `gimbal_pitch -> front_industrial_camera` | `industrial_camera` 宏 | 删除整个传感器实例 | 工业相机不参与导航；Nav2 代价地图已仅使用静态层和膨胀层 |
| `front_industrial_camera -> front_industrial_camera_optical_frame` | `industrial_camera` 宏 | 随相机实例一起删除 | 相机光学坐标系，仅用于图像，不属于导航核心链 |

### 停发校验

`nav_ws_stop_noncore_tf.sh` 在重新编译 `pb2025_robot_description` 后直接生成 URDF 并检查：

```text
frame front_rplidar_a2: absent
frame front_industrial_camera: absent
frame front_industrial_camera_optical_frame: absent
core frame base_footprint: present
core frame chassis: present
core frame gimbal_yaw: present
core frame gimbal_pitch: present
URDF frame validation passed.
```

`tf_after_edges.txt` 中同样搜索不到以上三个帧；`tf_after` 的 `view_frames` 输出也确认它们不存在。
原始描述文件备份位于 Ubuntu：

```text
~/nav_ws/.backup_simulation_robot_xmacro_before_tf_prune_20261229_193757
```

## 3. 保留的核心 TF 链

停发后从 `tf_after_edges.txt` 提取的导航相关结构如下（箭头为父帧到子帧）：

```text
map -> odom -> base_footprint -> chassis
chassis -> gimbal_yaw_odom -> gimbal_pitch_odom -> gimbal_yaw -> gimbal_pitch -> speed_monitor
gimbal_yaw -> gimbal_yaw_fake
chassis -> front_mid360
chassis -> front_left_wheel / front_right_wheel / rear_left_wheel / rear_right_wheel
chassis -> armor_support_frame_0..3 -> armor_0..3
chassis -> light_indicator
```

各段用途：

| 变换/分支 | 发布者 | 保留原因 |
| --- | --- | --- |
| `map -> odom` | `ground_truth_tf` 静态广播 | 地图把 Gazebo 出生点世界坐标 `(3.4, 9.5)` 定义为 `map=(0,0)`；静态单位变换把地图坐标系接到真值里程计坐标系 |
| `odom -> base_footprint` | `ground_truth_tf`（真值）/ `sensor_scan_generation`（官方模式） | Nav2 的核心机器人位姿输入；最终运行的 `tf_after` 中该变换约 619 Hz 发布 |
| `base_footprint -> chassis -> ... -> gimbal_yaw` | `robot_state_publisher` 与关节状态 | 机器人本体运动学链；`gimbal_yaw_fake` 依赖 `gimbal_yaw` |
| `gimbal_yaw -> gimbal_yaw_fake` | `fake_vel_transform` | 局部/全局代价地图和控制器使用 `gimbal_yaw_fake` 作为 `robot_base_frame` |
| `chassis -> front_mid360` | `robot_state_publisher` | 主 3D 雷达坐标系；官方 Point-LIO / 建图链需要，属于核心传感器帧 |
| 四个轮子、四个装甲板、`light_indicator`、`speed_monitor` | `robot_state_publisher` | 机器人模型组成、关节/可视化与仿真状态所需，不是本次待停发的相机/2D 雷达辅助帧 |

`tf_after` 中 `front_mid360` 仍然存在，说明只停发了指定的非核心帧，没有误删主雷达或导航核心链。

## 4. 重跑结果

停发并重启仿真与导航后，在终端 C 重跑同一单点任务并输出到独立文件：

```bash
ros2 run nav_mission single_goal.py --ros-args \
  -p goal_x:=2.0 -p goal_y:=0.0 -p goal_yaw:=0.0 \
  -p output:=results/task1_after.json
```

结果见 `results/task1_after.json`：

- `action_result`: `success`，`overall_result`: `success`
- 实际停点：`(2.0997, -0.0691)`，位置误差 **0.121275 m**（容差 0.15 m）
- 朝向误差：1.743333 rad（配置容差 6.28 rad）
- 用时：6.841 s，恢复次数：0

因此任务二满足“停发非核心 TF 后重跑同一导航任务仍成功”的要求。
