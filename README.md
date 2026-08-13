# 野生动物巡查系统

<p align="center">
  <strong>Wildlife Inspection System</strong><br>
  激光雷达定位 · 自主网格巡检 · 边缘端动物识别 · 视觉闭环对准
</p>

<p align="center">
  <img alt="ROS Noetic" src="https://img.shields.io/badge/ROS-Noetic-22314E?style=flat-square&logo=ros">
  <img alt="Ubuntu 20.04" src="https://img.shields.io/badge/Ubuntu-20.04-E95420?style=flat-square&logo=ubuntu&logoColor=white">
  <img alt="PX4 and MAVROS" src="https://img.shields.io/badge/Flight%20Stack-PX4%20%2B%20MAVROS-005BBB?style=flat-square">
  <img alt="RK3588 and RKNN" src="https://img.shields.io/badge/Edge%20AI-RK3588%20%2B%20RKNN-EA4335?style=flat-square">
  <img alt="Unitree LiDAR L2" src="https://img.shields.io/badge/LiDAR-Unitree%20L2-2A7F62?style=flat-square">
  <a href="LICENSE"><img alt="BSD 3-Clause License" src="https://img.shields.io/badge/Project%20License-BSD--3--Clause-2EA44F?style=flat-square"></a>
</p>

<p align="center">
  <a href="#codebase-overview">代码结构</a> ·
  <a href="#mission-demo">实机演示</a> ·
  <a href="#system-architecture">系统架构</a> ·
  <a href="#core-capabilities">核心能力</a> ·
  <a href="#quick-start">快速开始</a> ·
  <a href="#configuration">配置说明</a>
</p>

本项目是一套面向室内模拟野生动物巡查任务的无人机系统。平台以 **ROS Noetic、PX4 与 MAVROS** 为控制基础，通过 **Unitree LiDAR + Point-LIO** 提供定位，使用 **RK3588 NPU + RKNN YOLOv5** 识别五类动物，并由任务状态机完成网格路径规划、目标去重、悬停观测、视觉伺服、返航与降落。

| 子系统 | 输入 | 处理 | 输出 |
|---|---|---|---|
| 定位与建图 | Unitree L2 点云与 IMU | Point-LIO、坐标旋转、ToF 高度融合 | MAVROS vision pose |
| 动物识别 | 下视相机图像 | RKNN/YOLOv5、置信度与区域过滤 | 类别、框、中心误差、数量 |
| 任务规划 | 7 × 9 网格、障碍位置、当前位姿 | 路径规划、航点执行、轨迹约束 | PX4 位置/速度设定点 |
| 闭环观测 | 目标像素误差、飞行速度与高度 | 阻尼 Jacobian、滤波、限幅、中心锁定 | 水平速度或位置修正 |
| 结果管理 | 目标类别、位置、时间与网格 | 空间去重、冷却时间抑制 | 单次任务巡查记录 |

### Hardware Integration

下图展示了野生动物巡查无人机的机载硬件连接关系：Pixhawk 飞控负责飞行控制，Orange Pi 5 Pro 负责边缘端感知与任务逻辑，Unitree LiDAR L2、D435i 深度相机、下视相机、ToF 测距和激光器共同构成定位、识别与对准链路。

<p align="center">
  <img src="docs/media/hardware-wiring.png" alt="野生动物巡查无人机机载硬件接线图" width="760">
</p>

<p align="center"><sub>机载传感器、飞控、边缘计算平台与执行器连接示意</sub></p>

## Codebase Overview

> 这是整理后的可发布源码结构。编译目录、日志、点云缓存、训练数据、测试图片和历史备份未纳入仓库。

```text
wildlife-inspection-system/
├── src/
│   ├── drone_code/                 # 任务控制、路径规划、检测处理与视觉伺服
│   │   ├── include/electronic_fly/ # C++ 模块接口和数据结构
│   │   ├── src/                    # ROS 节点及核心算法实现
│   │   ├── scripts/                # RKNN 检测、标定和飞行数据分析工具
│   │   ├── config/                 # 巡检、相机、伺服、降落和去重参数
│   │   └── launch/                 # 完整任务与分模块启动入口
│   ├── animal_yolov5/              # RKNN 多线程推理辅助代码与动物模型
│   ├── lidar_transfer/             # Point-LIO 位姿到 MAVROS 视觉位姿的转换
│   ├── point_lio_unilidar/         # Unitree LiDAR 适配的 Point-LIO
│   ├── unitree_lidar_ros/          # Unitree L2 ROS 驱动
│   └── unitree_lidar_sdk/          # Unitree L2 SDK、头文件与预编译库
├── docs/media/                     # README 演示封面
├── THIRD_PARTY_NOTICES.md          # 第三方来源与许可
├── .gitignore
└── LICENSE
```

### Module Map

| 模块 | 主要文件 | 职责 |
|---|---|---|
| 任务状态机 | `src/drone_code/src/mission_controller.cpp` | 起飞、航点巡检、视觉处理、返航和降落 |
| 路径规划 | `src/drone_code/src/path_planning.cpp` | 根据网格与遮挡区域生成巡检路径 |
| 动物检测 | `src/drone_code/scripts/animal_detector_rknn.py` | 调用 RKNNLite2 推理并发布统一 JSON 结果 |
| 检测后处理 | `detection_processor.cpp`、`grid_detection_filter.cpp` | 置信度、面积、当前网格与地面投影过滤 |
| 目标去重 | `detection_deduplicator.cpp` | 按类别、空间距离和冷却时间抑制重复计数 |
| 视觉伺服 | `vision_servo_controller.cpp` | 像素误差滤波、阻尼 Jacobian、制动与中心锁定 |
| 轨迹约束 | `trajectory_optimizer.cpp` | 速度、加速度、航向角速度和跟踪误差约束 |
| 位姿桥接 | `src/lidar_transfer/src/lidar_transfer.cpp` | 坐标旋转并融合 ToF 高度，发布 vision pose |

## Mission Demo

<table>
  <tr>
    <td width="50%" align="center">
      <a href="https://github.com/livepoorloser/wildlife-inspection-system/releases/download/demo-2026-08/system-debugging.mp4">
        <img src="docs/media/system-debugging.jpg" alt="野生动物巡查系统联调画面">
      </a>
    </td>
    <td width="50%" align="center">
      <a href="https://github.com/livepoorloser/wildlife-inspection-system/releases/download/demo-2026-08/autonomous-inspection-flight.mp4">
        <img src="docs/media/autonomous-inspection-flight.jpg" alt="野生动物巡查无人机自主飞行演示">
      </a>
    </td>
  </tr>
  <tr>
    <td align="center"><strong>系统联调</strong><br>上位机观测、目标反馈与场地联调</td>
    <td align="center"><strong>自主巡检实飞</strong><br>模拟野生动物场地内的完整飞行过程</td>
  </tr>
</table>

点击封面可播放原始演示视频。完整素材也可在 [Demo Release](https://github.com/livepoorloser/wildlife-inspection-system/releases/tag/demo-2026-08) 中下载。

## System Architecture

```mermaid
flowchart TB
    subgraph SENSORS["机载传感器"]
        LIDAR["Unitree LiDAR L2<br/>点云 + IMU"]
        TOF["ToF 高度计"]
        CAMERA["下视相机"]
        FCU["PX4 Flight Controller"]
    end

    subgraph LOCALIZATION["定位链路"]
        DRIVER["unitree_lidar_ros"]
        POINTLIO["Point-LIO<br/>里程计与建图"]
        TRANSFER["lidar_transfer<br/>坐标与高度融合"]
    end

    subgraph PERCEPTION["视觉感知"]
        RKNN["RKNN YOLOv5<br/>五类动物识别"]
        FILTER["区域 / 投影 / 置信度过滤"]
        DEDUP["空间去重与任务记录"]
    end

    subgraph AUTONOMY["自主任务"]
        PLANNER["7 × 9 网格路径规划"]
        FSM["Mission Controller<br/>任务状态机"]
        SERVO["Vision Servo<br/>目标对准"]
        TRAJ["Trajectory Optimizer"]
    end

    LIDAR --> DRIVER --> POINTLIO --> TRANSFER
    TOF --> TRANSFER
    TRANSFER -->|vision pose| FCU
    CAMERA --> RKNN --> FILTER --> DEDUP --> FSM
    RKNN -->|像素中心误差| SERVO --> FSM
    PLANNER --> FSM --> TRAJ -->|MAVROS setpoint| FCU
    FCU -->|位置 / 速度 / 状态| FSM
```

### Mission Flow

```mermaid
flowchart LR
    READY["传感器与 FCU 就绪"] --> TAKEOFF["OFFBOARD / ARM<br/>自主起飞"]
    TAKEOFF --> PLAN["生成网格巡检路径"]
    PLAN --> CRUISE["逐航点巡检"]
    CRUISE --> DETECT{"发现有效目标?"}
    DETECT -- "否" --> CRUISE
    DETECT -- "是" --> ALIGN["悬停与视觉闭环对准"]
    ALIGN --> RECORD["类别 / 位置 / 网格去重记录"]
    RECORD --> DONE{"巡检完成?"}
    DONE -- "否" --> CRUISE
    DONE -- "是" --> RETURN["返回起飞点"]
    RETURN --> LAND["滑翔下降 / AUTO.LAND"]
```

## Core Capabilities

### 1. LiDAR Localization

- 支持 Unitree LiDAR L1/L2 的 Point-LIO 里程计与点云建图。
- `lidar_transfer` 将 `pointlio/odom` 旋转到飞行坐标系，并可使用 ToF 距离补充高度。
- 转换后的位姿发布到 `Drone_2/mavros/vision_pose/pose`，供 PX4 外部视觉融合使用。

### 2. Grid Inspection

- 默认场地建模为 **7 行 × 9 列、单格 0.5 m** 的巡检网格。
- 支持手动遮挡区域、外部规划路径、蛇形遍历方向与网格轴交换。
- 任务控制器统一管理起飞、航点悬停、目标处理、返回和降落。

### 3. Edge Animal Detection

默认模型识别以下五类目标：

| Label | 中文 | Label | 中文 | Label | 中文 |
|---|---|---|---|---|---|
| `tiger` | 老虎 | `peacock` | 孔雀 | `monkey` | 猴子 |
| `elephant` | 大象 | `wolf` | 狼 |  |  |

- RKNNLite2 在 RK3588 NPU 上执行 YOLOv5 推理。
- 发布目标类别、置信度、边界框、中心偏差、目标数量和调试图像。
- 可切换 OpenCV DNN、RKNN 或 HSV 色块检测后端，便于无 NPU 环境调试。

### 4. Visual Servo Control

- 根据动物检测框中心与激光/相机安装偏移计算目标像素。
- 支持比例模式与实测 2 × 2 阻尼 Jacobian 反解。
- 包含误差滤波、跳变检测、速度反馈阻尼、死区、指令限幅和锚点保护。
- 中心锁定状态机会在接近目标时完成制动、微拉回和稳定保持。

### 5. Detection Filtering and Deduplication

- 使用相机内参、畸变和安装关系将像素射线投影到地面。
- 可拒绝当前巡检网格之外的候选目标。
- 按类别、XY/Z 距离与冷却时间识别同一目标，避免相邻航点重复计数。

## Quick Start

### Environment

- Ubuntu 20.04 + ROS Noetic
- PX4 + MAVROS
- Orange Pi 5 Pro / RK3588（RKNN 模式）
- Unitree LiDAR L2、下视 USB 相机，可选 ToF 高度计
- OpenCV 4.x、PCL、Eigen3、LZ4
- RKNN Toolkit2 / RKNNLite2（仅板端 NPU 推理需要）

### Clone and Build

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/livepoorloser/wildlife-inspection-system.git

chmod +x wildlife-inspection-system/src/drone_code/scripts/*.py
chmod +x wildlife-inspection-system/src/animal_yolov5/*.sh

cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

仓库内的 `unitree_lidar_sdk` 已包含 `aarch64` 与 `x86_64` 预编译静态库。若平台架构不同，请使用 Unitree 官方 SDK 重新编译并替换对应库文件。

### Start the System

```bash
# 1. 启动 Unitree L2 ROS 驱动
roslaunch unitree_lidar_ros run_without_rviz.launch

# 2. 启动 Point-LIO
roslaunch point_lio_unilidar mapping_unilidar_l2.launch

# 3. 将 Point-LIO 位姿转换为 MAVROS vision pose
roslaunch lidar_transfer lidar_transfer.launch

# 4. 启动路径规划、任务控制器和 RKNN 动物检测
roslaunch drone_code Mission_controller.launch \
  detector_type:=rknn \
  use_rknn_detector:=true
```

仅调试主任务链路时，也可以使用：

```bash
roslaunch drone_code Competition.launch use_rknn_detector:=true
```

## Configuration

### Main Files

| 文件 | 内容 |
|---|---|
| `src/drone_code/config/mission_controller.yaml` | 网格、航点、检测、相机投影、视觉伺服、去重与降落参数 |
| `src/drone_code/launch/Mission_controller.launch` | 可切换 RKNN、OpenCV、HSV 与 legacy 检测后端 |
| `src/point_lio_unilidar/config/unilidar_l2.yaml` | L2 点云、IMU、滤波与建图参数 |
| `src/unitree_lidar_ros/config/config.yaml` | LiDAR 通信与 ROS 发布配置 |
| `src/lidar_transfer/launch/lidar_transfer.launch` | ToF 高度融合开关 |

### Platform-Specific Parameters

以下参数来自当前实机，不应直接视为通用值：

- 相机内参、畸变系数与下视安装方向。
- 相机和激光器相对机体中心的三轴偏移。
- 视觉伺服 Jacobian、控制符号、增益、死区和速度限制。
- `lidar_transfer.cpp` 中的坐标旋转角与 `Drone_2` 话题命名空间。
- 任务网格原点、行列方向、航点高度与降落策略。

更换机架、相机、镜头、激光雷达安装角或飞控坐标系后，必须重新完成标定，并先在拆桨状态下验证所有控制方向。

## Data and Models

- `src/animal_yolov5/rknnModel/best_i8.rknn`：当前五类动物量化模型。
- `src/animal_yolov5/rknnModel/yolov5_animal_5class.rknn`：五类动物模型副本。
- `src/animal_yolov5/rknnModel/yolov5s_relu_tk2_RK3588_i8.rknn`：Rockchip 示例模型。
- 训练数据、ONNX 训练输出、rosbag、PCD 地图和运行日志不纳入 Git。

## Safety

本仓库会向真实多旋翼发送位置与速度设定点。修改位姿来源、坐标旋转、检测目标、视觉控制、解锁或降落逻辑后，应先完成静态检查、仿真和拆桨台架测试。实飞前必须确认 RC 人工接管、PX4 failsafe、地理围栏、桨叶安全距离和场地隔离措施有效。

## Third-Party Software

Point-LIO、Unitree LiDAR SDK/ROS 驱动、RKNN 多线程辅助代码和模型工具遵循各自的上游许可。来源与许可边界见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。

## License

本项目原创代码使用 [BSD 3-Clause License](LICENSE)。仓库内第三方目录不因顶层许可而改变其原有许可证。
