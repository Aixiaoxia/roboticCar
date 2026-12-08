# Bunker RGB-D 与 2D 雷达建图与导航流程

| 场景 | 当前进度 |
| --- | --- |
| House 仿真 | 已验证 Gazebo、键盘遥控、RTAB-Map 栅格地图和 Nav2 两层代价地图启动。自主到点仍待验证。 |
| Bunker 真车 | 本机日志记录了 Astra RGB-D 与轮速里程计参与建图，已有 `map/bunker_real.db`（来自本机 2026-11-22 的手动建图）。深度配准、外参精度及旧图重定位效果仍需实车核验。真车 Nav2 专用配置和到点验收尚待完成。 |

建图时，RTAB-Map 用 RGB-D 图像和底盘里程计生成栅格地图并保存数据库。导航时，RTAB-Map 读取原数据库做重定位并提供 `map → odom`，底盘提供 `odom → base_footprint`（仿真）或 `odom → base_link`（真车）。Nav2 用地图规划路径，用局部障碍数据更新代价地图，最终向底盘发送 `/cmd_vel`。命名地点工具通过 `/navigate_to_pose` 发送目标。

## 1. 启动入口

本机 Bash 终端会加载 AGX 工作区，SLAM launch 会按需加载已构建的 RTAB-Map 工作区。可以在任意目录执行，例如：

```bash
ros2 launch bunker_bringup bunker_hardware.launch.py
```

新机器按[依赖和补丁构建说明](SLAM_AND_REPOSITORY.md)准备工作区并加载相应环境。需要隔离仿真和真车时，在各自的终端设置不同的 `ROS_DOMAIN_ID`，同一套流程的所有节点和命令使用同一个域。

建图、定位和导航默认随 SLAM launch 打开 RViz；无桌面环境时可加 `rviz:=false`。真车 RViz 默认从车后上方看向车头前方，随 `base_link` 平移和转向，同时显示由 `/rtabmap/mapData` 重建的 RGB-D 彩色点云、二维栅格地图 `/rtabmap/map` 和 TF。滚轮可调整跟随距离。**RGB-D Color Map** 用建图关键帧的 RGB、深度和优化位姿重建三维点云。

项目默认地图目录是 `/home/aixiaoxiao/agx_ws/map`。House 使用 `bunker_house.db`，真车使用 `bunker_real.db`。启动时可用 `database_path:=/绝对路径/文件.db` 指定其他数据库。

### 选择建图传感器

`mapping_sensor:=rgbd` 是默认模式，使用 RGB-D 生成栅格图。`mapping_sensor:=rgbd_lidar`
同时接收 RGB-D 和二维 `LaserScan`。RTAB-Map 保留图像用于视觉地点识别和彩色三维地图，
用 2D 雷达 ICP 校正相邻位姿约束并生成二维占据栅格。`odom_source` 仍单独选择底盘或视觉里程计，
仿真保持默认的 `wheel`。

| 场景 | RGB-D 默认数据库 | RGB-D + 雷达默认数据库 |
| --- | --- | --- |
| House | `map/bunker_house.db` | `map/bunker_house_rgbd_lidar.db` |
| 真车 | `map/bunker_real.db` | `map/bunker_real_rgbd_lidar.db` |

加载旧图定位或导航时沿用建图时的 `mapping_sensor`；另存的地图要传入实际的 `database_path`。
需要 RTAB-Map 窗口可加 `rtabmap_viz:=true`。在 RViz 可勾选 **2D LiDAR**。实机的 **RGB-D Color Map** 默认开启，随着建图关键帧实时更新。中途打开时，可以用该项下的 **Download map** 补载之前采集的彩色地图。已经打开的实机 RViz 若提示找不到地图服务，将 **Download namespace** 改为 `/rtabmap/rtabmap` 后重试。
实机扫描话题不同时，把 **2D LiDAR** 显示项的 Topic 改为实际话题。

使用随项目安装的 RTAB-Map 工作区时，更新代码后重新安装 House 模型、launch 和融合参数：

```bash
cd ~/rtabmap_ros
source /opt/ros/humble/setup.bash
source install/local_setup.bash
colcon build --packages-select rtabmap_demos --allow-overriding rtabmap_demos --cmake-args -DBUILD_TESTING=OFF
```

## 2. House 仿真建图

**终端 A · 启动 Gazebo、Bunker、RTAB-Map 和 RViz**

```bash
ros2 launch bunker_bringup bunker_slam.launch.py scene:=house mode:=map
```

首次建图保存到 `map/bunker_house.db`。默认文件已存在时，launch 自动在同一目录创建带时间戳的新数据库，并在日志中打印路径。显式指定 `database_path` 时，该路径须可用于新建地图。

切换到 RGB-D + 雷达时，在相同入口选择传感器模式。Gazebo 模型会发布 `/scan`，
静态 TF 为 `base_footprint → laser_link`。

```bash
ros2 launch bunker_bringup bunker_slam.launch.py scene:=house mode:=map mapping_sensor:=rgbd_lidar
# 也可以用脚本启动，默认使用 ROS_DOMAIN_ID=78
bash ~/agx_ws/scripts/start_bunker_slam.sh house-map mapping_sensor:=rgbd_lidar
```

纯建图期间关闭 Nav2。

**终端 B · 键盘遥控**

```bash
TURTLEBOT3_MODEL=waffle ros2 run turtlebot3_teleop teleop_keyboard
```

按终端提示操作，空格停车。沿可通行区域缓慢走一圈，在 RViz 中观察 `/map`，尽量回到起点附近以便闭环。需要导出二维栅格图时，在建图节点仍运行的情况下另开终端执行：

```bash
ros2 run nav2_map_server map_saver_cli -t /map -f "${HOME}/agx_ws/map/bunker_house" \
  --ros-args -p use_sim_time:=true
```

导出的 YAML 和 PGM 用于查看或作为静态栅格图使用。后续 RTAB-Map 重定位仍要用 `.db`。结束建图时先停车并退出遥控，再在终端 A 按 Ctrl+C，等 RTAB-Map 正常退出并写完数据库。

## 3. House 仿真加载地图并导航

关闭旧仿真实例。在终端 A 执行以下命令，自动加载 `map/bunker_house.db` 并启动 Gazebo、RTAB-Map 定位和 Nav2：

```bash
ros2 launch bunker_bringup bunker_slam.launch.py scene:=house mode:=nav
```

要加载另存的地图，加上 `database_path:=/绝对路径/文件.db`。默认出生点为 `x_pose:=-2.0 y_pose:=0.5`。能看到建图时相同的场景特征有助于重定位。

发目标前确认 RViz 中机器人落在地图正确位置，局部和全局代价地图有数据，同时检查 TF 和 action：

```bash
ros2 run tf2_ros tf2_echo map base_footprint --ros-args -p use_sim_time:=true
# 上一条持续输出，按 Ctrl+C 后再查 action。
ros2 action info /navigate_to_pose
ros2 lifecycle get /bt_navigator
```

在 RViz 用 **Nav2 Goal** 选择地图内的空闲位置并拖出朝向。也可以在终端发目标。下例先交互输入地图上的空闲点，目标朝向为 yaw 0：

```bash
read -r -p '输入目标在 map 中的 x y（米，以空格分隔）: ' goal_x goal_y
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: $goal_x, y: $goal_y}, orientation: {w: 1.0}}}}" \
  --feedback
```

### 记录和导航到命名地点

在地图定位稳定时，先把车手动开到要记录的地点，停车并退出遥控。仿真使用 `base_footprint`，真车记录时改为 `base_link`。每张地图使用各自的地点 YAML。

```bash
PLACES="$HOME/agx_ws/map/bunker_house_places.yaml"
ros2 run bunker_named_places places --config "$PLACES" record 门口 --base-frame base_footprint
ros2 run bunker_named_places places --config "$PLACES" list
ros2 run bunker_named_places places --config "$PLACES" go 门口
```

首次 `record` 会创建 YAML。更新同名地点时给 `record` 加 `--replace`。记录依赖 TF，`go` 还依赖已激活的 Nav2，并等待导航结果。

## 4. 真车建图与重定位

以下假设 CAN 接口是 `can0`、波特率为 500000。底盘接线见 [Bunker ROS 2](../README_BUNKER_ROS2.md)。

**终端 A · 一次启动底盘、Astra Pro 和相机外参 TF**

```bash
ip -details link show can0
# can0 尚未配置且硬件使用 500000 bit/s 时执行
sudo ip link set can0 up type can bitrate 500000
ros2 launch bunker_bringup bunker_hardware.launch.py port_name:=can0
```

Bunker Mini 加 `is_bunker_mini:=true`。外参默认使用初始估计（前方 90 mm、高 539 mm、水平朝前），按[外参标定流程](BUNKER_ASTRA_相机外参标定流程.md)核验后，通过 `camera_x`、`camera_y`、`camera_z` 和 `camera_roll`、`camera_pitch`、`camera_yaw` 传入米和弧度。

硬件 launch 将 Astra 内部光学 TF 发布到 `/tf_static`，使 RTAB-Map 可以查询不同图像时间戳的相机外参。Astra 默认请求硬件配准。根据驱动日志和实际图像核对深度与 RGB 图的分辨率、光学坐标系和画面边缘。硬件配准不可用时，在终端 A 加 `depth_registration:=false`，提供软件配准输出，然后在终端 B 加 `depth_topic:=/实际配准输出话题`。

**终端 B · 启动 RTAB-Map 和 RViz**

```bash
ros2 launch bunker_bringup bunker_slam.launch.py scene:=real mode:=map
```

首次建图保存到 `map/bunker_real.db`。默认文件已有数据时自动另存为 `map/bunker_real_日期_时间_微秒.db`，实际路径见启动日志中的 `RTAB-Map database`。要在下一次定位时使用新图，把该路径传给 `database_path`。

运行后先在静止状态检查输入、TF 和 RViz 地图，再按需另开终端低速遥控采集：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.10 -p turn:=0.30
```

手动采集和导航时，`/cmd_vel` 由当前控制方式独占。先退出 AprilTag 跟随和其他遥控。真车需要导出栅格图时，使用 `ros2 run nav2_map_server map_saver_cli -t /rtabmap/map -f "$HOME/agx_ws/map/bunker_real"`。结束时先停车，再正常退出 RTAB-Map 等待数据库写完。

保持终端 A 运行。结束终端 B 的建图 launch 后，在同一终端加载已有地图：

```bash
ros2 launch bunker_bringup bunker_slam.launch.py scene:=real mode:=localize
```

默认读取 `map/bunker_real.db`。要加载另存的地图，加上 `database_path:=/绝对路径/文件.db`。让相机先看到地图中已采集过的区域，然后核对 `map → base_link` 与 RViz 位姿。

### 真车 RGB-D + 2D 雷达

实机融合模式默认启动 OriginBot VP100L 驱动，从 `/dev/ttyUSB0` 读取扫描并发布到 `/scan`。
驱动使用已加载的 `vp100_ros2`；未加载时，建图入口从 `~/originbot_lidar_ws/install` 加载它。
驱动已在本机单独编译。使用外部驱动时，在建图入口加 `start_lidar_driver:=false`。
雷达、Astra、底盘和 RTAB-Map 使用同一个 ROS 域和时间基准。

实机选择融合模式时，SLAM launch 默认发布 `base_link → laser_link`。初始值按雷达在相机正上方
约 15 cm 估算，平移为 `(0.090, 0.0, 0.689)` m。雷达水平安装，从上往下看相对车头逆时针
旋转 90°，默认 `lidar_yaw:=1.5707963267948966`。用 `lidar_frame` 指定实际
`LaserScan.header.frame_id`，并用 `lidar_x/y/z`、`lidar_roll/pitch/yaw` 覆盖为实测外参（米、弧度）。
如果 URDF、驱动或 Bunker 硬件 launch 已发布同一个雷达 TF，在 SLAM launch 传入
`publish_lidar_tf:=false`。启动融合建图后可用 `ros2 run tf2_ros tf2_echo base_link laser_link`
检查变换，末尾替换为实际扫描帧名。

另开终端启动建图。将 `scan_topic` 改为实际话题。默认 `qos_scan:=2`（Best Effort），
如需指定 Reliable 可用 `qos_scan:=1`。使用视觉或轮速辅助视觉里程计时，硬件和 SLAM 的
`odom_source` 取相同值。

```bash
ros2 launch bunker_bringup bunker_slam.launch.py scene:=real mode:=map \
  mapping_sensor:=rgbd_lidar
```

开始遥控前，检查 `/scan`、配准后的 RGB-D 相机话题及 `odom → base_link` TF，
确认日志持续输出 RTAB-Map 更新且 RViz 的 `/rtabmap/map` 有数据。融合图重定位使用
`scene:=real mode:=localize mapping_sensor:=rgbd_lidar`，并沿用建图时的扫描话题。
如使用脚本，实机默认 `ROS_DOMAIN_ID=79`，硬件终端也需设置为同一个域。

**真车 Nav2 的接入条件**

仓库当前提供的是 House 专用 Nav2 启动和参数。真车需要独立的 Nav2 参数，使用实际底盘轮廓、`base_link`、现场验证过的障碍物源，并让静态层订阅 RTAB-Map 的 `/rtabmap/map`（或将地图统一重映射为 `/map`）。真车使用 `use_sim_time:=false`。这些配置准备好后，终端 A 的硬件 launch 继续运行，在终端 B 用 `ros2 launch bunker_bringup bunker_slam.launch.py scene:=real mode:=nav nav2_params:=/实际路径/bunker_nav2.yaml` 同时启动旧图定位和 Nav2。完成定位、代价地图和速度链路验收后，才能用第 3 节的 action 或命名地点命令试跑真车。

可按[轮速与视觉融合建图方案](BUNKER_轮速与视觉融合建图方案.md)切换轮速、视觉和融合模式，比较走廊建图效果。

## 5. 快速排查

实机建图终端显示启动状态、数据库路径和进程异常退出提示。RTAB-Map、图像同步、雷达和 RViz
的详细输出（包括 PCL 输出）写入启动时显示的 `~/.ros/log/...` 会话目录，按进程区分。


| 现象 | 检查 |
| --- | --- |
| 终端看不到节点或话题 | 确认每个终端都加载了工作区，且同场景使用相同的 `ROS_DOMAIN_ID`。 |
| 真车有图像但无地图 | 用 `ros2 topic hz` 检查 RGB、深度、内参和 `/odom`。用 `ros2 topic info -v` 检查 QoS，再看 `ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame` 是否有输出。 |
| Nav2 启动但无法规划 | 确认机器人在正确的地图位置、`bt_navigator` 为 active、全局代价地图有静态图，局部代价地图接收到障碍数据。 |
| 导航出现速度冲突 | 用 `ros2 topic info -v /cmd_vel` 查发布者，退出仍在发布的遥控或跟随节点。 |
