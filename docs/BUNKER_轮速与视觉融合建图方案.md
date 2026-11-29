# Bunker 轮速与视觉融合建图对比

用同一条走廊比较轮速、RGB-D 视觉和融合三种里程计。沿用 Astra Pro、外参 TF、RTAB-Map 和现有 RViz 配置。默认是 `wheel`，现有启动命令可以照常使用。

## 1. 选择里程计

| `odom_source` | 里程计输入 | 预期用途 |
| --- | --- | --- |
| `wheel` | Bunker 底盘 `/odom` | 作为基线，观察履带里程计的航向误差 |
| `visual` | RTAB-Map RGB-D 视觉里程计 | 判断走廊纹理能否支撑连续的视觉跟踪 |
| `fused` | 轮速增量作为运动先验，RGB-D 帧间配准修正位姿 | 观察能否减轻地图变形，同时跨过短暂的视觉失跟 |

这里使用 RTAB-Map 自带的轮速运动先验。视觉配准正常时输出视觉校正结果。视觉失跟时，只要仍有 RGB-D 帧和对应时刻的轮速 TF，就用轮速增量维持 TF；连续失跟时会尝试重新初始化视觉里程计。这一段主要依赖轮速，仍可能漂移。相机断流或轮速 TF 缺失时，融合模式也可能停止更新。

三种模式都由 RTAB-Map SLAM 发布 `map → odom`。轮速模式由底盘发布 `odom → base_link`；视觉模式由视觉里程计发布该变换；融合模式由视觉里程计发布 `odom → odom_wheel`，底盘发布 `odom_wheel → base_link`。在视觉和融合模式中，原始轮速消息仍可从 `/wheel/odom` 读取。

## 2. 启动

先按[建图与导航流程](BUNKER_建图与导航流程.md)准备 CAN，并保证两个终端在同一 ROS 域。两个 launch 必须使用同一个 `odom_source`。切换模式前停车并结束建图，等数据库写完，再重启两个 launch。

**终端 A · 真车硬件**

```bash
ros2 launch bunker_bringup bunker_hardware.launch.py odom_source:=fused
```

**终端 B · RTAB-Map 和 RViz**

```bash
ros2 launch bunker_bringup bunker_slam.launch.py scene:=real mode:=map odom_source:=fused \
  database_path:="$HOME/agx_ws/map/corridor_fused_$(date +%Y%m%d_%H%M%S).db"
```

测试另两组时，把两条命令中的 `odom_source:=fused` 同时改为 `odom_source:=wheel` 或 `odom_source:=visual`，并相应修改数据库文件名里的 `corridor_fused_`。使用同一套底盘型号、相机配准和外参参数。建图前在起点静止几秒，看到日志中出现 `rtabmap (1)` 等处理记录再出发。

在融合模式下可另开终端做只读检查：

```bash
ros2 run tf2_ros tf2_echo odom_wheel base_link
ros2 run tf2_ros tf2_echo odom base_link
```

每条命令持续输出，按 Ctrl+C 结束后再运行下一条。第一条有输出而第二条一直没有输出时，检查 `/rtabmap/rgbd_image` 是否在发布，并查看 `bunker_rgbd_odometry` 的失跟或 TF 告警。

## 3. 对比方法

1. 在有独特门牌或可辨识物体的地方标记起点和车头朝向。三组用相机朝向一致的起点、同一条约 10 米的路线和相近的低速。
2. 单程先看墙是否弯曲，以及同一侧墙是否出现重影。到终点可以停一下，记下单程效果。
3. 返回起点后恢复出发方向，停 2–3 秒。记录是否出现首尾全局闭环，以及是否仍有双墙。比较时以闭环前的回起点误差或原始里程计为辅，避免用闭环后被拉回的位姿评价里程计。
4. 保存三张独立数据库。至少比较单程墙形、回起点的位置和朝向误差、视觉失跟次数，以及首尾是否有有效闭环。地图整体旋转时用墙的直线度和重合程度比较，地图坐标轴朝向本身可以不同。

如果融合只改善单程墙形，但返程依然没有闭环，说明运动估计改善了，仍需单独检查返程视角、特征重复和图像重叠。融合模式当前用于实车对比，效果需用走廊采集结果验证。
