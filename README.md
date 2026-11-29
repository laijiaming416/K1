# C30D 麦轮底盘 · 雷达 · SLAM · Nav2 · 定点取放

## 1. 简介

![C30D 麦轮底盘 + 6 轴机械臂实车](assets/robot-c30d.png)

一台语音指令驱动的移动抓取机器人：起点 → 导航到 A 点取物 → 相机与机械臂抓取 → 导航回起点。C30D 主控只做运动控制与 IMU，K1 开发板负责感知、导航、抓取与语音。

四轮麦克纳姆轮抓取机器人，车体 30 × 25 cm，可建图、可定位、可自主导航避障，并在指定点抓取物体带回起点。

```mermaid
flowchart LR
    A["语音 / 服务触发"] --> B["导航到取物点 A"]
    B --> C["相机拍照 · 模型选择目标"]
    C --> D["机械臂抓取"]
    D --> E["导航回起点"]
    E --> F["语音播报"]
```

职责划分：

| 部分      | 职责                              |
| ------- | ------------------------------- |
| C30D 主控 | 四轮闭环 PID、里程计、IMU 采集与零偏补偿、电池、蜂鸣器 |
| K1 开发板  | 串口链路、雷达驱动、自过滤、定位、建图、导航、抓取、语音    |
| C1 雷达   | 直接插开发板 USB                      |

## 2. 硬件清单

| 部件  | 说明                                                                       |
| --- | ------------------------------------------------------------------------ |
| 主控  | C30D，固件负责底盘全部实时控制                                                        |
| 开发板 | 进迭时空 muse pi pro，Ubuntu 22.04 + ROS 2 Humble |
| 雷达  | SLAMTEC C1，360°，10 Hz，最小量程 0.05 m                                        |
| 机械臂 | 6 轴 + 夹爪，串口控制                                                            |
| 相机  | USB 2.0 相机，`/camera/image_raw/compressed`                                |
| 手柄  | `/dev/input/js0`                                                         |
| 供电  | 11.0 ~ 12.2 V；10.5 V 告警、10.0 V 切断                                        |

串口分配：

| 设备节点           | 芯片      | 用途                | 波特率    |
| -------------- | ------- | ----------------- | ------ |
| `/dev/ttyACM0` | CH9102F | C30D 底盘链路（USART3） | 460800 |
| `/dev/ttyUSB0` | CP2102N | C1 雷达转接板          | 460800 |
| `/dev/ttyUSB1` | CH340   | 机械臂主板             | 115200 |

## 3. 系统架构

### 3.1 数据流

```mermaid
flowchart LR
    subgraph C30D["C30D 固件"]
        FW["四轮 PID · 里程计 · IMU · 电池 · 蜂鸣器"]
    end

    BASE["c30d_base"]
    MUX["cmd_mux"]
    JOY["joy_teleop"]
    NAV["nav2 / amcl / costmap"]
    SLAM["slam_toolbox"]
    FILTER["scan_filter"]
    LIDAR["C1 雷达"]

    MISSION["mission_node"]
    GRASP["grasp_node"]
    ARM["arm_node"]
    CAM["camera_node"]
    VOICE["语音 asr / tts / dialog"]

    FW <-->|"CMD_VEL ⇄ ODOM · IMU · STATUS"| BASE
    BASE -->|"/odom · /imu · /tf"| NAV
    BASE -->|"/odom · /imu"| SLAM
    BASE -->|"/battery_state"| NAV
    NAV -->|"/cmd_vel"| MUX
    JOY -->|"/cmd_vel_joy"| MUX
    MUX -->|"/cmd_vel_final"| BASE
    BASE -->|"/buzz"| FW

    LIDAR -->|"/scan"| FILTER
    FILTER -->|"/scan_filtered"| NAV
    FILTER -->|"/scan_filtered"| SLAM

    VOICE -->|"/voice/intent"| MISSION
    MISSION -->|"导航目标"| NAV
    MISSION -->|"/grasp"| GRASP
    GRASP -->|"运动指令"| ARM
    CAM -->|"图像"| GRASP
    MISSION -->|"/mission/state"| VOICE
```

### 3.2 节点表

| 节点                       | 包              | 职责                                |
| ------------------------ | -------------- | --------------------------------- |
| `c30d_base`              | c30d_base      | 串口收发、里程计、IMU、电池、TF                |
| `rplidar_node`           | rplidar_ros    | 官方 SDK 驱动 C1，发 `/scan`            |
| `laser_link_tf`          | tf2_ros        | 静态 TF `base_link → laser_link`    |
| `scan_filter`            | c30d_viz       | 挖掉车心 0.20 m 盲区 → `/scan_filtered` |
| `car_outline`            | c30d_viz       | 车体线稿                              |
| `cmd_mux`                | mecanum_teleop | 手柄与导航指令仲裁 → `/cmd_vel_final`      |
| `joy_teleop`             | mecanum_teleop | 手柄 → `/cmd_vel_joy`，使能与调速，`/buzz` |
| `map_server` / `amcl`    | nav2           | 地图发布、粒子滤波定位                       |
| `controller_server`      | nav2           | DWB 局部规划与避障                       |
| `planner_server`         | nav2           | 全局路径                              |
| `bt_navigator`           | nav2           | 行为树（重规划与恢复）                       |
| `behavior_server`        | nav2           | 恢复行为（后退、原地转）                      |
| `mode_manager`           | mecanum_nav    | 建图/导航模式切换、生命周期管理                  |
| `pose_restorer`          | mecanum_nav    | 从文件恢复初始位姿                         |
| `map_web_view`           | mecanum_nav    | 网页监控，端口 8080                      |
| `mission_node`           | jetarm_mission | 任务状态机：导航 → 抓取 → 返回                |
| `grasp_node`             | jetarm_grasp   | 三视角模型驱动抓取，`/grasp` 服务             |
| `arm_node`               | jetarm_arm     | 机械臂运动、命名位姿、锁力与卸力                  |
| `camera_node`            | jetarm_camera  | 图像采集与内参                           |
| `asr` / `tts` / `dialog` | jetarm_*       | 语音识别、合成、对话                        |

### 3.3 TF 树

```mermaid
graph TD
    MAP["map"] -->|"amcl / slam_toolbox"| ODOM["odom"]
    ODOM -->|"c30d_base"| BASE["base_link"]
    BASE -->|"静态 0.025 · 0 · 0.115"| LASER["laser_link"]
    BASE -->|"静态 -0.08 · -0.025 · 0.10 · yaw -90°"| IMU["imu_link"]
    BASE --> OBJ["相机与机械臂坐标系"]
```

`base_link` 原点在车体几何中心，+X 朝车头、+Y 朝左、+Z 朝上，yaw 逆时针为正。

### 3.4 话题表

| 话题                             | 类型                               | 频率     |
| ------------------------------ | -------------------------------- | ------ |
| `/odom`                        | `nav_msgs/Odometry`              | 50 Hz  |
| `/imu/data_raw`                | `sensor_msgs/Imu`                | 100 Hz |
| `/battery_state`               | `sensor_msgs/BatteryState`       | 2 Hz   |
| `/battery_voltage`             | `std_msgs/Float32`               | 2 Hz   |
| `/scan`                        | `sensor_msgs/LaserScan`          | 10 Hz  |
| `/scan_filtered`               | `sensor_msgs/LaserScan`          | 10 Hz  |
| `/tf`                          | `tf2_msgs/TFMessage`             | 50 Hz  |
| `/cmd_vel`                     | `geometry_msgs/Twist`            | 20 Hz  |
| `/cmd_vel_joy`                 | `geometry_msgs/Twist`            | 20 Hz  |
| `/cmd_vel_final`               | `geometry_msgs/Twist`            | 20 Hz  |
| `/buzz`                        | `std_msgs/UInt8`                 | 事件驱动   |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage`    | 相机帧率   |
| `/plan`                        | `nav_msgs/Path`                  | 有目标时   |
| `/mission/state`               | `jetarm_interfaces/MissionState` | 1 Hz   |
| `/voice/intent`                | `jetarm_interfaces/Intent`       | 事件驱动   |

### 3.5 底盘协议帧

```text
AA 55 | type | len | payload | crc16
```

CRC 为 CRC-16/CCITT-FALSE。

| type   | 名称       | 方向  | 负载                    |
| ------ | -------- | --- | --------------------- |
| `0x01` | CMD_VEL  | 下发  | vx, vy, wz（m/s、rad/s） |
| `0x02` | CMD_ZERO | 下发  | 空                     |
| `0x03` | CMD_BUZZ | 下发  | 1 字节，响几声              |
| `0x10` | ODOM     | 上报  | 位置、姿态、四轮速度            |
| `0x11` | IMU      | 上报  | 加速度、角速度、姿态四元数         |
| `0x12` | STATUS   | 上报  | 电池、状态字                |

链路超时 250 ms，超时自动停车。

## 4. 运行环境

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

`ROS_DOMAIN_ID` 与 `RMW_IMPLEMENTATION` 必须每台机器一致，否则互相看不见话题。

## 5. 编译

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build
```

本工作区包含 16 个模块，`colcon build` 全部编译通过。

## 6. 快速开始

导航：

```bash
ros2 launch mecanum_nav robot.launch.py start_mode:=navigation \
    map_name:=c30d_map map:=$HOME/maps/c30d_map.yaml rviz:=false web:=true
```

建图：

```bash
ros2 launch mecanum_nav robot.launch.py start_mode:=mapping map_name:=c30d_map
```

手动驾驶：

```bash
ros2 launch mecanum_teleop joy_drive.launch.py
```

按 START 使能，摇杆控制，肩键调速，再按 START 停车。

整机（导航 + 抓取）：

```bash
# 终端 1
ros2 launch mecanum_nav robot.launch.py start_mode:=navigation \
    map_name:=c30d_map map:=$HOME/maps/c30d_map.yaml rviz:=false web:=true

# 终端 2
ros2 launch jetarm_bringup pickup.launch.py
```

## 7. 机械臂与抓取（定点取放）

```mermaid
flowchart TD
    S["起点"] --> N1["导航到取物点 A"]
    N1 --> G["相机拍照 · 机械臂抓取"]
    G --> N2["导航回起点"]
    N2 --> E["播报已取回"]
```

关键接口：

| 接口                | 类型            | 用途                                                              |
| ----------------- | ------------- | --------------------------------------------------------------- |
| `/mission/target` | `PoseStamped` | 设定取物点 A                                                         |
| `/mission/start`  | `Trigger`     | 开始任务                                                            |
| `/mission/cancel` | `Trigger`     | 取消任务                                                            |
| `/mission/state`  | 话题            | 状态：idle · armed · to_target · grasping · to_home · done · error |
| `/grasp`          | `Grasp` 服务    | 执行抓取                                                            |
| `/arm/carry`      | `Trigger`     | 收拢到运输位                                                          |
| `/arm/home`       | `Trigger`     | 回初始位                                                            |
| `/arm/goto_pose`  | `NamedPose`   | 到命名位姿（home / photo / transport）                                 |
| `/voice/intent`   | 话题            | 语音意图：mission_start · stop                                       |

### 7.1 相机与标定

| 项   | 值                                   |
| --- | ----------------------------------- |
| 话题  | `/camera/image_raw/compressed`      |
| 内参  | `jetarm_camera/config/handeye.json` |

### 7.2 分阶段调试开关

| 开关                                 | 作用                 |
| ---------------------------------- | ------------------ |
| `skip_nav:=true`                   | 不导航，只在原地验证抓取       |
| `skip_grasp:=true`                 | 不抓取，只验证 A → 起点的导航  |
| `JETARM_GRASP_ENABLE_MOTION=false` | 不起机械臂与任务节点，只起相机与抓取 |
| `JETARM_GRASP_ENABLE_PICK=false`   | 允许观察但不下抓取指令        |

## 8. 关键参数

### 8.1 几何

| 项    | 值            |
| ---- | ------------ |
| 轮径   | 100 mm       |
| 轮距   | 195 mm       |
| 旋转力臂 | 202.5 mm     |
| 车体   | 300 × 250 mm |

### 8.2 传感器安装

| 项      | 值                           |
| ------ | --------------------------- |
| 雷达位置   | 车心前 25 mm、高 115 mm、0° 朝车头   |
| IMU 位置 | (-80, -25, 100) mm，yaw -90° |

### 8.3 速度与安全

| 项     | 值                      |
| ----- | ---------------------- |
| 底盘限速  | 0.40 m/s、0.80 rad/s    |
| 指令频率  | 50 Hz                  |
| 看门狗   | 250 ms                 |
| 导航限速  | 0.25 m/s、0.80 rad/s    |
| 手柄限速  | 0.30 m/s（scale 0.5 起步） |
| 自过滤半径 | 0.20 m                 |

### 8.4 导航参数

| 项         | 值                 |
| --------- | ----------------- |
| 雷达话题      | `/scan_filtered`  |
| footprint | ±0.15 × ±0.125 m  |
| 膨胀半径      | 0.30 m            |
| 控制器频率     | 20 Hz             |
| 进度检查      | 0.15 m / 20 s     |
| 到达精度      | 0.15 m / 0.15 rad |
| 任务到达判定    | 0.35 m            |

### 8.5 电池

| 项   | 值      |
| --- | ------ |
| 告警  | 10.5 V |
| 切断  | 10.0 V |

## 9. 使用流程

### 9.1 建图与存图

```mermaid
flowchart LR
    A["起建图模式"] --> B["低速走完房间 · 绕两圈闭合回环"]
    B --> C["检查墙体与轮廓"]
    C --> D["map_saver_cli 存图"]
    D --> E["停全部 · 起导航模式"]
```

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/c30d_map \
    --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=10000.0
```

### 9.2 定点取放

```mermaid
flowchart LR
    A["起 robot.launch 与 pickup.launch"] --> B["2D Pose Estimate 定位"]
    B --> C["地图上选取物点 A"]
    C --> D["语音或 /mission/start 触发"]
    D --> E["去 A 抓取 → 回起点 → 播报"]
```

### 9.3 网页监控

浏览器打开 `http://<板卡IP>:8080/`。

## 10. 故障排查

### 10.1 车不动，但路径正常

`cmd_mux` 的 `nav_topic` 不是 `/cmd_vel`。确认启动时传了 `nav_topic:=/cmd_vel`（`cmd_mux.py` 默认是 `/cmd_vel_nav`）。检查 `ros2 topic info /cmd_vel | grep Subscription`。

### 10.2 odom 不更新、计数冻结

两个 `base_node` 抢同一个 `/dev/ttyACM0`，字节流被劈成两半。先全部停干净再起，`pgrep -af base_node` 只能有 1 个。

### 10.3 话题看不到、RViz 空白

`ROS_DOMAIN_ID` 或 `RMW_IMPLEMENTATION` 不一致。用 `ros2 topic list` 能否看到 `/scan` 判断。

### 10.4 雷达启动失败 SL_RESULT_OPERATION_TIMEOUT

上一个 `rplidar_node` 没退干净，串口还被占。用 `fuser -v /dev/ttyUSB0` 查。

### 10.5 雷达乱跳

有程序往 `/dev/ttyUSB0` 写数据。`joy_teleop` 的 `buzzer_port` 置空，蜂鸣器走 `/buzz` 由固件响。

### 10.6 原地转向被判失败

`progress_checker` 原为 0.5 m / 10 s，麦轮原地转向不算移动，改为 0.15 m / 20 s。

### 10.7 差最后几厘米到不了

`xy_goal_tolerance` 0.10 m 太紧，改为 0.15。

### 10.8 激光贴不上地图

`amcl` 没收到初始位姿，或地图有断口。点 2D Pose Estimate，或换墙角完整的区域再点。

### 10.9 导航栈莫名 inactive

`bond_timeout` 4 s 太短，负载高时心跳丢包就拆栈。`robot.launch.py` 已设 `bond_timeout=0`。

### 10.10 slam 和定位同时跑

两个节点同时发 `map→odom`，机器人在地图上疯狂跳动。建图与定位二选一。

### 10.11 建图有重影

走太快、转弯急、回环没闭合。降速并绕两圈。

### 10.12 跑一会儿断电停车

电池掉到 10.0 V 被固件切断。

### 10.13 message type mismatch

改了 `jetarm_interfaces` 但只编了部分包。必须全量 `colcon build`。

### 10.14 pkill 把执行命令的 shell 也杀了

`pkill -f "xxx"` 会匹配到同一条命令行里的字符串，导致输出断在半截。用 `pkill -f "[x]xx"` 或写进脚本文件。

### 10.15 相机或串口被占

用 `fuser -v /dev/video8 /dev/ttyACM0 /dev/ttyUSB1` 查占用进程。

## 11. 目录结构

| 目录                      | 说明                          |
| ----------------------- | --------------------------- |
| `src/c30d_base`         | C30D 串口驱动：odom、imu、电池、TF    |
| `src/c1_lidar`          | C1 雷达 launch 与静态 TF         |
| `src/rplidar_ros`       | 思岚官方节点与 SDK 2.1.0           |
| `src/c30d_viz`          | `scan_filter`、`car_outline` |
| `src/c30d_slam`         | slam_toolbox 建图参数           |
| `src/mecanum_nav`       | 总启动、nav2 参数、模式管理、位姿恢复、网页面板  |
| `src/mecanum_teleop`    | 手柄、指令仲裁                     |
| `src/jetarm_arm`        | 机械臂运动、命名位姿、锁力               |
| `src/jetarm_camera`     | 相机采集与内参                     |
| `src/jetarm_grasp`      | 模型驱动抓取                      |
| `src/jetarm_interfaces` | 自定义消息与服务                    |
| `src/jetarm_mission`    | 任务状态机                       |
| `src/jetarm_asr`        | 语音识别                        |
| `src/jetarm_tts`        | 语音合成                        |
| `src/jetarm_dialog`     | 对话                          |
| `src/jetarm_bringup`    | 整机与拾取启动、系统脚本                |

启动入口：

| 文件                                       | 用途                       |
| ---------------------------------------- | ------------------------ |
| `mecanum_nav/launch/robot.launch.py`     | 总启动，`start_mode` 决定建图或导航 |
| `mecanum_nav/launch/hardware.launch.py`  | 底盘、雷达、自过滤                |
| `jetarm_bringup/launch/pickup.launch.py` | 机械臂、相机、抓取、任务             |
| `jetarm_bringup/launch/full.launch.py`   | 整机（含语音）                  |

## 12. 已知限制

| #   | 限制                                      |
| --- | --------------------------------------- |
| 1   | 只能看见雷达扫描平面（离地 115 mm）上的障碍，更矮的物体与悬空物体看不见 |
| 2   | 玻璃、镜子不可靠，激光会穿透或乱反射                      |
| 3   | 抓取精度依赖相机内参与手眼标定，机械臂姿态或相机位置变动后需重新标定      |
| 4   | 局部避障只看 3 × 3 m 窗口，地图外的新障碍只能靠局部绕行        |

## 13. 致谢

| 项目                        | 用途              |
| ------------------------- | --------------- |
| Navigation2 (nav2)        | 导航、DWB、代价地图、行为树 |
| slam_toolbox              | 在线异步建图          |
| Slamtec rplidar_sdk 2.1.0 | C1 雷达驱动         |
| CycloneDDS                | 跨机通信            |
