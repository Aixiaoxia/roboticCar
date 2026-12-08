# Bunker 实车相机与雷达联合建图启动记录

2026-12-06 在 ROS 2 Humble 上验证了 Astra RGB-D、VP100L 二维雷达和 Bunker 轮速里程计的联合建图。RTAB-Map 持续更新，`/rtabmap/map` 发布了 295 × 218 的二维栅格，分辨率为 0.05 m。各终端使用相同的 `ROS_DOMAIN_ID`。

## 终端 A · 启动底盘和 Astra

开启底盘电源，接好 CAN 线、相机和雷达 USB。若 `can0` 尚未启动，按本机使用的 500 kbps 启动。

```bash
cd /home/aixiaoxiao/agx_ws
source ./setup_humble.bash
sudo ip link set can0 up type can bitrate 500000
ip -s link show can0
candump can0
```

看到持续的 CAN 帧后，按 Ctrl+C 退出 `candump`，再启动硬件。底盘日志应出现 `Detected protocol: AGX_V2` 和 `Using CAN bus to talk with the robot`，相机日志应显示设备已启动。

```bash
ros2 launch bunker_bringup bunker_hardware.launch.py port_name:=can0
```

## 终端 B · 启动联合建图

```bash
cd /home/aixiaoxiao/agx_ws
source ./setup_humble.bash
ros2 launch bunker_bringup bunker_slam.launch.py \
  scene:=real mode:=map mapping_sensor:=rgbd_lidar
```

建图入口启动 VP100L，默认读取 `/dev/ttyUSB0` 并发布 `/scan`。实车建图和定位默认打开 RTAB-Map 显示配置，导航默认打开带 **Nav2 Goal** 和代价地图的 Nav2 显示配置。无桌面运行时可以加 `rviz:=false`。

如果日志提示 `/dev/ttyUSB0: No such file or directory`，且系统能识别到 CH340（`1a86:7523`），本机曾遇到 `brltty-udev.service` 匹配同一设备。仅在当前不使用盲文显示器时执行下列临时处理。执行第一行后拔插一次雷达 USB，再执行第二行确认设备，随后重启建图。屏蔽在系统重启后失效。

```bash
sudo systemctl mask --runtime --now brltty-udev.service
ls -l /dev/ttyUSB* /dev/serial/by-id/
```

## 终端 C · 按需单独打开 RViz

实车 launch 会为 RViz 清理 Snap 相关环境。如果窗口关闭后要单独重开建图视图，可以使用以下命令。

```bash
cd /home/aixiaoxiao/agx_ws
env -u LD_LIBRARY_PATH -u LD_PRELOAD \
    -u GTK_PATH -u GTK_MODULES -u GTK_EXE_PREFIX \
    -u GTK_IM_MODULE_FILE -u GTK_IM_MODULE -u QT_IM_MODULE \
    -u QT_PLUGIN_PATH -u QT_QPA_PLATFORM_PLUGIN_PATH \
    bash --noprofile --norc -c '
      source ./setup_humble.bash
      source "$HOME/rtabmap_ros/install/local_setup.bash"
      export LD_LIBRARY_PATH="$HOME/.local/rtabmap-0.24.2/lib:$LD_LIBRARY_PATH"
      exec ros2 run rviz2 rviz2 -d "$PWD/config/bunker_rtabmap.rviz"
    '
```

**彩色三维地图**在 RViz 左侧的 **RGB-D Color Map** 中。它从 `/rtabmap/mapData` 接收关键帧并重建点云。中途打开 RViz 时，展开该项并点击 **Download map** 补载之前的关键帧，服务命名空间为 `/rtabmap/rtabmap`。点云最大深度默认 4 m，可用滚轮拉近车头前方查看。实时相机点云可通过新增 **PointCloud2** 显示项订阅 `/camera/depth/points`。

## 终端 D · 验证、遥控和保存

保持车辆静止，依次检查雷达频率、底盘里程计 TF 和二维地图尺寸。前两条检查持续输出，看到结果后按 Ctrl+C 进入下一条。

```bash
cd /home/aixiaoxiao/agx_ws
source ./setup_humble.bash
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_link
ros2 topic echo /rtabmap/map --once --field info
```

若 `odom → base_link` 不连通，检查硬件终端的底盘进程是否已退出。确认 CAN 持续收到数据后重启终端 A 的硬件 launch。

确认地图尺寸非零后，退出 AprilTag 跟随及其他遥控，再启动低速键盘遥控。

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.10 -p turn:=0.30
```

结束时先停车并退出遥控，再在终端 B 按 Ctrl+C，等 RTAB-Map 写完数据库。实际路径见启动日志中的 `RTAB-Map database`。本次验证使用的是 `map/bunker_real_rgbd_lidar_20261206_153545_219926.db`。

## 使用已保存的地图导航

保持终端 A 的底盘和相机运行。停车并退出键盘遥控和 AprilTag 跟随，然后在终端 B 结束原来的建图或定位进程，避免重复启动雷达和 RTAB-Map。建图结束后等待数据库写完，再在终端 B 执行：

```bash
cd /home/aixiaoxiao/agx_ws
source ./setup_humble.bash
ros2 launch bunker_bringup bunker_slam.launch.py \
  scene:=real mode:=nav mapping_sensor:=rgbd_lidar \
  database_path:="$PWD/map/bunker_real_rgbd_lidar_20261206_153545_219926.db" \
  nav2_params:="$PWD/config/bunker_nav2.yaml"
```

RTAB-Map 从 `.db` 载入旧图并提供定位，Nav2 使用 `/rtabmap/map` 作为静态地图，两层代价地图使用 `/scan` 更新障碍物。实车配置使用半径 0.40 m 的圆形底盘，前进速度上限 0.15 m/s，转速上限 0.40 rad/s。

启动时全局代价地图可能暂时提示等待 `map` TF。等待 `Managed nodes are active` 后再检查导航接口：

```bash
ros2 lifecycle get /bt_navigator
ros2 action info /navigate_to_pose
ros2 topic info /cmd_vel -v
```

确认导航器为 `active`、`/navigate_to_pose` 有服务端，并且 `/cmd_vel` 上有底盘订阅。导航默认打开 RViz，视角从车后上方跟随 `base_link` 移动和转向，可滚动缩放。

从已建图区域启动。在 RViz 确认车辆位姿、雷达扫描和旧图墙面一致，并确认代价地图能显示现场障碍。首次在开阔处用工具栏的 **Nav2 Goal** 选一个近距离目标，拖出箭头设置目标朝向。如需取消，在 **Navigation 2** 面板取消当前任务。本机已验证 Nav2 启动、地图接收、导航接口和底盘订阅，实车自主到点仍需现场验证。

外参、旧图重定位及栅格图导出见 [Bunker 建图与导航流程](BUNKER_建图与导航流程.md)。

## 在 RViz 保存命名地点

另开加载过工作区的终端，为当前地图指定一个地点文件，再输入要保存的名字：

```bash
PLACES="$HOME/agx_ws/map/bunker_real_rgbd_lidar_20261206_153545_219926.places.yaml"
ros2 run bunker_named_places places --config "$PLACES" pick "实验室门口"
```

看到等待选点提示后，在导航 RViz 里选择 **2D Goal Pose**，在地图上按下鼠标并拖出朝向箭头，松开后会保存位置和朝向。这个工具使用 `/bunker/named_place_pose`，选点时车不会移动。**Nav2 Goal** 用于立即开始导航。更新同名地点时给 `pick` 加 `--replace`。

```bash
ros2 run bunker_named_places places --config "$PLACES" list
ros2 run bunker_named_places places --config "$PLACES" go "实验室门口"
```

`go` 会向当前 Nav2 发送目标。换图后使用与新地图对应的地点 YAML。
