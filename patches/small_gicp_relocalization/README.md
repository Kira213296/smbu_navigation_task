# small_gicp_relocalization 慢仿真兼容补丁

本目录是上游 `small_gicp_relocalization`（SMBU 仓库中的定位模块）的源码补丁，最终在
8 vCPU、软件渲染、RTF 0.2 的 VM 中完成全部导航任务。**GICP 配准算法本身没有改动**，
只修改执行调度、时间戳、线程安全和线程数使用：

1. `publishTransform()` 用 `this->now()` 给 `map->odom` 打时间戳；
2. 为配准定时器和 20 Hz TF 发布定时器使用独立的 mutually-exclusive 回调组，并保存回调组 `shared_ptr` 为成员，
   防止构造结束即销毁；
3. 用 `data_mutex_` 保护 `accumulated_cloud_`、`result_t_`、`previous_result_t_` 等并发读写；
4. `performRegistration()` 在锁内取出本批累积点云并换入一个新的空云，使配准期间订阅回调仍可继续累积；
5. `voxelgrid_sampling_omp` 显式传入 `num_threads_`，让 `num_threads` 参数对降采样生效。

此外，Ubuntu 工作区的 `small_gicp_relocalization/CMakeLists.txt` 中注册独立节点时必须使用多线程执行器：

```cmake
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_node
  EXECUTOR MultiThreadedExecutor
)
```

并保持工作区已有的 Humble 构建补丁（`package.xml`/`CMakeLists.txt` 显式链接本地的
`small_gicp::small_gicp`）。

`pb2025_nav_bringup/launch/localization_launch.py` 中的兼容补丁
（见 `../ground_truth_launch/localization_launch.py`）把 `small_gicp_relocalization_node`
从 `nav2_container` 中移出，作为独立进程启动；否则 Nav2 的 `component_container_isolated`
会让 GICP 配准阻塞 TF 发布。

本工作区实际使用的 GICP 轻量参数在
`pb2025_nav_bringup/config/simulation/nav2_params.yaml` 的 `small_gicp_relocalization` 段：

```yaml
num_threads: 2
num_neighbors: 10
global_leaf_size: 0.25
registered_leaf_size: 0.15
max_dist_sq: 1.0
```

最终在该配置下，任务一停发前/停发后单点导航与任务三四路点 `FollowWaypoints` 均成功；
任务三四点误差为 `0.170597 / 0.115108 / 0.142094 / 0.123427 m`，全部 ≤0.20 m。
调试过程与最终统一配置见根目录 README 第 4、6 节。
