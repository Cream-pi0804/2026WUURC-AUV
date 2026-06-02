# AUV 传感器驱动与状态估计工作空间

本仓库是一个面向 **AUV（自主水下航行器）** 的 ROS 2 工作空间，负责完成水下航行器的
**传感器驱动、数据解析、多源数据融合（EKF）与推进器控制下发** 等核心功能。

系统将下位机（STM32）与高精度组合导航传感器（FDILink AHRS/IMU/GNSS）的数据统一接入
[`robot_localization`](http://docs.ros.org/en/noetic/api/robot_localization/html/index.html)
的扩展卡尔曼滤波器（EKF），输出经过滤波的最优位姿与速度估计，供上层导航与控制使用。

---

## 系统架构

```
                 ┌────────────────────────┐
   FDILink ──────►  ahrs_driver_node (C++) ├──► /imu, /gps/fix, /euler_angles ...
   IMU/GNSS       └────────────────────────┘
                                                       ┌──────────────────────┐
                 ┌────────────────────────┐            │  ekf_filter_node      │
   STM32 ◄──────►│  serial (Python)        ├──/auv/state/imu ───►│ (robot_localization) ├──► /auv/odometry
   下位机        │  - 解析欧拉角/深度/DVL  ├──/auv/state/depth ──►│   融合 IMU+深度+DVL  │
                 │  - 下发 8 轴推进器控制  ├──/auv/state/dvl_speed►└──────────────────────┘
                 └────────────────────────┘
                          ▲
                          │ /auv/control/thrusters (上层规划下发)
```

TF 树：`map → odom → base_link → gyro_link`

---

## 功能包说明

| 功能包 | 类型 | 说明 |
| --- | --- | --- |
| `stm32` | ament_python | STM32 串口通信节点：接收下位机传感器原始数据（欧拉角、深度、DVL 速度），转换为 EKF 所需的带协方差标准消息并发布；同时订阅推进器控制量并下发给 STM32。包含 EKF 配置文件 `auv_ekf.yaml`。 |
| `fdilink_ahrs`（目录 `fdilink_ahrs_ROS2`） | ament_cmake (C++) | FDILink AHRS/IMU/GNSS 组合导航传感器驱动，发布 IMU 姿态、GPS 定位、磁力计、欧拉角、NED 里程计等话题；附带 `imu_tf_node` 将 IMU 四元数广播为 TF。 |
| `auv_interfaces` | ament_cmake | 自定义接口（消息/服务）功能包，预留扩展。 |

---

## 节点与话题

### `stm32/serial`（Python 串口节点）

- **订阅**
  - `/auv/control/thrusters` (`std_msgs/Float32MultiArray`)：8 轴推进器控制量，下发给 STM32。
- **发布**
  - `/auv/state/imu` (`sensor_msgs/Imu`)：由欧拉角转换得到的姿态四元数。
  - `/auv/state/depth` (`geometry_msgs/PoseWithCovarianceStamped`)：深度计数据（写入位置 Z 轴，参考系 `odom`）。
  - `/auv/state/dvl_speed` (`geometry_msgs/TwistWithCovarianceStamped`)：DVL 三轴线速度。
- **主要参数**：`port`（默认 `/dev/ttyUSB1`）、`baudrate`（默认 `115200`）、`auto_reconnect`、`reconnect_interval`、`frame_id`（默认 `base_link`）。
- **特性**：独立后台读线程 + 读写锁、串口断线自动重连、按 `\n` 切包防粘包/半包。

STM32 上行数据帧格式（逗号分隔，`$` 起始，`E*` 结束）：

```
$,P,<pitch>,R,<roll>,Y,<yaw>,D,<depth>,X,<vx>,Y,<vy>,Z,<vz>,E*\r\n
```

> 角度默认按角度制接收并在节点内转为弧度；若 STM32 已发送弧度，请移除 `serial.py` 中的 `* (math.pi/180.0)`。

下行推进器控制帧格式：

```
#,<t0>,<t1>,...,<t7>,*\r\n
```

### `fdilink_ahrs/ahrs_driver_node`（C++ 驱动）

- **发布**：`/imu`、`/gps/fix`、`/magnetic`、`/mag_pose_2d`、`/euler_angles`、`/system_speed`、`/NED_odometry`。
- **主要参数**：`serial_port_`（默认 `/dev/wheeltec_FDI_IMU_GNSS`）、`serial_baud_`（默认 `921600`）、`imu_frame_id_`（`gyro_link`）、`device_type_`（`1` = ENU 变换）、`if_debug_`。

### `fdilink_ahrs/imu_tf_node`

- 订阅 `/imu`，将四元数姿态广播为 `world → gyro_link` 的 TF 变换。

### `ekf_filter_node`（robot_localization）

- 融合三路传感器，输出重映射后的里程计 `/auv/odometry`：
  - `imu0` ← `/imu`（仅姿态 + 角速度）
  - `pose0` ← `/auv/state/depth`（仅 Z 位置）
  - `twist0` ← `/auv/state/dvl_speed`（仅线速度 X/Y/Z）
- `two_d_mode: false`（3D 运动）、`frequency: 30Hz`、发布 `odom → base_link` 的 TF。
- 配置文件：`src/stm32/config/auv_ekf.yaml`。

---

## 环境依赖

- Ubuntu + ROS 2（建议 Humble，含 `ament_cmake` / `ament_python` / `colcon`）
- ROS 2 包：`rclcpp`、`rclpy`、`sensor_msgs`、`geometry_msgs`、`nav_msgs`、`std_msgs`、`tf2`、`tf2_ros`、`robot_localization`
- Python：`pyserial`

```bash
sudo apt install ros-${ROS_DISTRO}-robot-localization ros-${ROS_DISTRO}-tf2-ros
pip install pyserial
```

---

## 构建

```bash
cd ~/Auv
colcon build --symlink-install
source install/setup.bash
```

---

## 运行

一键启动完整传感器驱动链与 EKF 融合：

```bash
ros2 launch stm32 auv_sensor.launch.py
```

单独启动各节点：

```bash
# 仅启动 FDILink AHRS 驱动
ros2 launch fdilink_ahrs ahrs_driver.launch.py

# 仅启动 IMU → TF 广播
ros2 launch fdilink_ahrs imu_tf.launch.py
```

---

## 串口设备配置

FDILink 传感器使用 udev 别名 `/dev/wheeltec_FDI_IMU_GNSS`，STM32 使用 `/dev/ttyUSB1`。
如需配置 udev 别名规则，可参考：

```bash
bash src/fdilink_ahrs_ROS2/wheeltec_udev.sh
```

如串口号不同，请在对应 launch 文件中修改 `serial_port_` / `port` 参数，并确认设备读写权限：

```bash
sudo usermod -aG dialout $USER   # 重新登录后生效
```

---

## 目录结构

```
Auv/
├── src/
│   ├── auv_interfaces/      # 自定义接口包（预留）
│   ├── fdilink_ahrs_ROS2/   # FDILink AHRS C++ 驱动 (包名 fdilink_ahrs)
│   │   ├── include/         # 头文件 (ahrs_driver.h, crc_table.h, ...)
│   │   ├── src/             # ahrs_driver.cpp / imu_tf.cpp / crc_table.cpp
│   │   └── launch/          # ahrs_driver.launch.py / imu_tf.launch.py
│   └── stm32/               # STM32 串口节点 (Python)
│       ├── stm32/serial.py  # 串口收发与 EKF 消息封装
│       ├── config/auv_ekf.yaml
│       └── launch/auv_sensor.launch.py
└── README.md
```

---

## 维护者

奶油糖派 · <3310056144@qq.com>
