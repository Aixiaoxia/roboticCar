# Bunker 机器人跟随、建图与导航

基于 ROS 2 Humble 的 AgileX Bunker / Bunker Mini 工作区，集成 Astra RGB-D 相机、AprilTag 目标跟随、RTAB-Map 建图和 Nav2 导航，并提供相机外参标定、控制参数调试与实验记录工具。

香橙派与其他 Linux 机器共用仓库根目录的代码。原 `roboticCar-linux` 工作区的有效改动已合入主项目，无需单独构建嵌套目录。

## 功能

- **AprilTag 跟随**：识别 tag36h11 ID 0，匹配检测时间戳对应的 TF，使用卡尔曼滤波估计目标平面位置与相对速度。
- **控制与调参**：支持 `proportional`、`outer_pi`、`cascade_pi`、`cascade_pd` 和 `cascade_pid`，提供图像面板、使能/停止操作及参数调整入口。
- **速度保护**：独立保护节点处理限速、加速度限制、命令超时和深度检查；跟随启动后保持禁用，需操作员明确使能。
- **建图与导航**：支持 House 仿真、真车 RGB-D / RGB-D + 二维雷达建图、旧图重定位及 Nav2 导航入口。
- **实验工具**：记录跟随试次、速度曲线和 rosbag，保存标定数据、地图及命名地点。

仓库包含实验记录和部分已验证流程；新机器上的驱动接入、相机标定、地图重定位及自主到点效果需要现场核验。

## 环境与硬件

运行环境为 **Ubuntu 22.04 + ROS 2 Humble**，使用系统 Python 3.10、colcon、CMake 和 rosdep。构建与运行前退出 Conda 环境。

真车使用 Bunker 底盘、SocketCAN 兼容 CAN 适配器和 Astra Pro 相机；融合雷达建图还需对应的二维雷达驱动。以下命令以仓库位于 `~/agx_ws`、CAN 接口为 `can0` 为例，实际接口和相机安装参数需按设备调整。

## 获取与构建

```bash
git clone --recurse-submodules https://github.com/Aixiaoxia/roboticCar.git ~/agx_ws
cd ~/agx_ws

# 已克隆的仓库也可用此命令补齐依赖源码。
git submodule update --init --recursive
```

四个子模块分别是 `apriltag_ros`、`bunker_ros2`、`ros2_astra_camera` 和 `ugv_sdk`。依赖安装和本地补丁步骤见 [构建与部署说明](docs/SLAM_AND_REPOSITORY.md)。其中相机驱动需要 libuvc/libusb 等原生依赖；补丁在干净子模块上应用一次，已有修改时先检查，避免重复应用。

安装好 ROS、原生依赖并按说明应用补丁后，在仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
bash scripts/build_humble.sh
source setup_humble.bash
```

新机器尚未配置 rosdep 时，先执行一次 `sudo rosdep init`，再执行 `rosdep update`。构建脚本只扫描根目录的 `src/`，使用系统 Python，并关闭 CMake 测试注册。每个新终端都需加载 `setup_humble.bash`。

RTAB-Map、Nav2 和 House 仿真需要额外依赖，完整版本、补丁和编译步骤见 [建图依赖说明](docs/SLAM_AND_REPOSITORY.md)。

## AprilTag 跟随

### 一键启动真车

连接底盘和相机，配置 CAN 后启动：

```bash
cd ~/agx_ws
sudo ip link set can0 up type can bitrate 500000
ip -details link show can0

bash scripts/start_all.sh tag_size:=0.15
```

`tag_size` 是标记黑色方框外边长，单位为米，按实测值填写。总启动入口默认使用 `mode:=mounted`、`hardware:=true`、`centered_forward_mount:=true`，启动相机、检测器、底盘、跟随、深度监控和控制面板。该安装模式要求相机刚性固定、居中且水平朝前；其他安装方式见 [完整使用指南](docs/Bunker_AprilTag_ROS2_完整使用指南.md)。

启动后先核对图像、目标距离和保护状态，再通过面板使能。已有相机或底盘节点运行时，应先退出旧节点，或显式传入 `start_camera:=false`、`start_base:=false` 复用它们。

无桌面环境可使用终端控制：

```bash
bash scripts/start_all.sh --cli tag_size:=0.15
```

### 选择配置

| 配置文件 | 用途 |
| --- | --- |
| `follow_config.yaml` | 默认配置入口，符号链接到 `src/bunker_tag_follower/config/follow.yaml`；当前默认模式为 `cascade_pi` |
| `config/follow_proportional.yaml` | 香橙派实车比例控制参数；线速度上限 0.2 m/s、角速度上限 0.1 rad/s、深度停车阈值 0.3 m、目标观测超时 0.25 s |

选用实车比例控制配置：

```bash
cd ~/agx_ws
bash scripts/start_all.sh config:="$PWD/config/follow_proportional.yaml" tag_size:=0.15
```

修改配置前先禁用跟随并确认车辆停止，退出原启动进程后再重新启动。两份配置保留各自的超时与深度检查开关，切换时需核对这些值；配置文件不会自动热加载。

### 仅启动跟随预览

相机和 AprilTag 检测器已独立运行时，可只启动跟随与速度保护：

```bash
bash scripts/start_tag_follow.sh mode:=handheld hardware:=false
```

此入口默认是手持相机预览模式，不向底盘 `/cmd_vel` 输出。相机、检测和叠加画面的独立启动方法见 [AprilTag 说明](README_APRILTAG.md)。

## 建图与导航

准备好 RTAB-Map 等依赖后，可使用以下入口；各命令按任务分别运行：

```bash
# House 仿真建图，脚本默认 ROS_DOMAIN_ID=78。
bash scripts/start_bunker_slam.sh house-map

# 加载 House 地图并启动导航。
bash scripts/start_bunker_slam.sh house-nav /绝对路径/house.db

# 真车 RGB-D + 二维雷达建图，脚本默认 ROS_DOMAIN_ID=79。
bash scripts/start_bunker_slam.sh real-map mapping_sensor:=rgbd_lidar

# 使用同一传感器模式加载旧图做定位。
bash scripts/start_bunker_slam.sh real-localize /绝对路径/real.db mapping_sensor:=rgbd_lidar
```

真车建图前需准备底盘里程计、RGB-D 图像和相机安装 TF；雷达融合还需检查扫描话题与雷达外参。同一任务的所有终端使用一致的 `ROS_DOMAIN_ID`。跟随与导航都可能向底盘输出速度，运行时只保留当前任务的控制入口。

地图默认保存到 `map/`。RTAB-Map 重定位使用 `.db` 数据库，导出的 `.pgm` / `.yaml` 栅格图不能替代数据库。数据库及 SQLite 附属文件已被 Git 忽略，需要单独备份。

完整的传感器配置、地图导出、真车导航和命名地点操作见 [建图与导航流程](docs/BUNKER_建图与导航流程.md) 及 [实车启动记录](docs/BUNKER_实车相机与雷达联合建图启动记录.md)。

## 项目结构

```text
src/
  bunker_tag_follower/   跟随节点、控制策略、面板、标定及测试
  bunker_follow_msgs/    跟随控制自定义消息
  bunker_bringup/        工作区启动与配置安装
  bunker_named_places/   命名地点记录与导航工具
  apriltag_ros/          AprilTag 检测子模块
  bunker_ros2/           Bunker 驱动子模块
  ros2_astra_camera/     Astra 驱动子模块
  ugv_sdk/              底盘 SDK 子模块
config/                 RViz、导航及可选实车参数
launch/                 相机、硬件、标定和 SLAM 启动文件
scripts/                构建、启动、辨识及实验记录脚本
patches/                依赖源码与 RTAB-Map 集成补丁
docs/                   操作指南、调参方案和实验报告
map/                    地图文件
simulation/             Simulink 模型与 MATLAB 参数
```

## 验证与实验

安装 pytest、NumPy、SciPy 和 PyYAML 后，在仓库根目录运行控制逻辑单元测试：

```bash
PYTHONPATH=src/bunker_tag_follower /usr/bin/python3 -m pytest src/bunker_tag_follower/test -q
```

在已构建并加载环境的 Ubuntu / ROS 2 Humble 机器上，还可运行隔离 ROS 域的集成检查：

```bash
source setup_humble.bash
/usr/bin/python3 src/bunker_tag_follower/test/check_ros_pipeline.py
/usr/bin/python3 src/bunker_tag_follower/test/check_depth_pipeline.py
```

集成检查覆盖跟随预览、目标丢失、TF 延迟、看门狗及深度检查等场景，不能替代实车验证。实验录制使用 `scripts/record_follow_experiment.py`，工况和数据说明见 [跟随调参实验方案](docs/Bunker_AprilTag_跟随参数调试实验方案.md)。

## 更多文档

- [Bunker + Astra + AprilTag 完整使用指南](docs/Bunker_AprilTag_ROS2_完整使用指南.md)
- [Bunker 底盘接入](README_BUNKER_ROS2.md)
- [跟随控制包说明](src/bunker_tag_follower/README.md)
- [依赖构建与 House 仿真部署](docs/SLAM_AND_REPOSITORY.md)
- [Simulink 控制模型](simulation/README.md)

提交时保留源码、配置、文档和依赖补丁；`build/`、`install/`、`log/`、地图数据库与本地生成数据按 `.gitignore` 留在本机。
