#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
@file auv_sensor.launch.py
@brief AUV 传感器驱动与 EKF 融合启动文件
@author 奶油糖派
@date 2026

功能概述:
本 launch 文件负责一次性启动 AUV 系统的完整传感器驱动链和状态估计链，
包括以下四个节点的编排与参数配置:

1. **STM32 串口节点** (stm32/serial)
   - 接收 STM32 下位机发来的传感器原始数据 (欧拉角、深度、DVL 速度)
   - 发布 EKF 融合所需的标准消息 (/auv/state/imu, /auv/state/depth, /auv/state/dvl_speed)
   - 订阅上位机控制指令 (/auv/control/thrusters) 并下发给 STM32

2. **FDILink AHRS 驱动节点** (fdilink_ahrs/ahrs_driver_node)
   - 通过串口接收 FDILink IMU/GNSS 组合导航传感器的原始数据
   - 发布 IMU 姿态、GPS 定位、磁力计、欧拉角、NED 里程计等话题

3. **robot_localization EKF 融合节点** (robot_localization/ekf_node)
   - 融合来自 STM32 和 FDILink 的多源传感器数据
   - 输出经过卡尔曼滤波后的最优状态估计 (/auv/odometry)

4. **静态 TF 发布节点** (tf2_ros/static_transform_publisher)
   - 发布 base_link → gyro_link 的静态坐标变换
   - 告知系统 FDILink AHRS 传感器在机器人本体上的安装位置

使用方法:
    ros2 launch stm32 auv_sensor.launch.py

依赖:
    - stm32 功能包 (Python 串口节点)
    - fdilink_ahrs 功能包 (C++ AHRS 驱动)
    - robot_localization 功能包 (EKF 融合)
    - tf2_ros 功能包 (静态 TF 发布)
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    """
    生成 LaunchDescription 对象，定义所有需要启动的节点及其参数配置。

    返回:
        LaunchDescription: 包含所有节点定义的启动描述对象，
                          ROS 2 launch 系统将按照配置依次启动这些节点。
    """

    # ==================== EKF 配置文件路径 ====================
    # 指向你的 ekf 配置文件路径 (请把 'your_package_name' 换成你实际存放 yaml 的包名)
    # EKF 配置文件定义了: 输入话题映射、融合策略、过程噪声/测量噪声协方差矩阵等
    ekf_config_path = os.path.join(
        get_package_share_directory('stm32'),
        'config',
        'auv_ekf.yaml'
    )

    # ==================== 1. STM32 串口通信节点 (Python) ====================
    # 职责: 接收 STM32 下位机传感器数据，下发控制指令
    stm32_node = Node(
        package='stm32',
        executable='serial',           # 对应 setup.py 中 entry_points 的 'serial'
        name='serial',                 # 节点运行时名称
        output='screen',               # 日志输出到终端 (方便调试)
        parameters=[{
            'port': '/dev/ttyUSB1',   # 👈 假设 IMU 占用了别名，这里强行把 STM32 扔到 ttyUSB1！
            'baudrate': 115200         # 波特率 (需与 STM32 固件配置一致)
        }]
    )

    # ==================== 2. FDILink AHRS 驱动节点 (C++) ====================
    # 职责: 解析 FDILink IMU/GNSS 传感器协议，发布标准 ROS 2 消息
    ahrs_node = Node(
        package='fdilink_ahrs',            # C++ 节点所在的包名
        executable='ahrs_driver_node',     # CMakeLists.txt 中定义的可执行文件名
        name='ahrs_bringup',               # 节点运行时名称
        output='screen',                   # 日志输出到终端
        parameters=[{
            'if_debug_': False,            # 是否开启调试模式 (打印十六进制原始数据)
            'serial_port_': '/dev/wheeltec_FDI_IMU_GNSS',  # FDILink 传感器串口设备路径
            'serial_baud_': 921600,        # 波特率 (FDILink 默认 921600)
            'imu_topic': '/imu',           # IMU 数据发布话题
            'imu_frame_id_': 'gyro_link',  # IMU 坐标系 ID (与静态 TF 的 child_frame 一致)
            'mag_pose_2d_topic': '/mag_pose_2d',   # 2D 磁航向发布话题
            'Magnetic_topic': '/magnetic',         # 磁力计原始数据发布话题
            'Euler_angles_topic': '/euler_angles', # 欧拉角发布话题
            'gps_topic': '/gps/fix',               # GPS 定位数据发布话题
            'twist_topic': '/system_speed',        # 机体速度发布话题
            'NED_odom_topic': '/NED_odometry',     # NED 里程计发布话题
            'device_type_': 1              # 坐标系类型 (0: 原始, 1: ENU 变换)
        }],
    )

    # ==================== 3. EKF 融合节点 (robot_localization) ====================
    # 职责: 融合 IMU、深度、DVL 速度等多源数据，输出最优状态估计
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',             # robot_localization 提供的 EKF 节点
        name='ekf_filter_node',            # 节点运行时名称
        output='screen',
        parameters=[ekf_config_path],      # 从 YAML 文件加载 EKF 配置参数
        remappings=[
            # 将 EKF 默认输出的 /odometry/filtered 话题重映射为 /auv/odometry
            # 方便下游导航/控制节点统一订阅
            ('odometry/filtered', '/auv/odometry')
        ]
    )

    # ==================== 4. 静态 TF 变换发布节点 ====================
    # 职责: 发布 base_link → gyro_link 的静态坐标变换
    # 告诉 TF 系统 FDILink AHRS 传感器安装在机器人本体的什么位置
    #
    # 参数顺序: x y z yaw pitch roll parent_frame child_frame
    # - (0, 0, 0): AHRS 传感器安装在机器人重心位置，无平移偏移
    # - (0, 0, 0): AHRS 传感器与机器人本体坐标系对齐，无旋转偏移
    # - base_link:  父坐标系 (机器人本体中心)
    # - gyro_link:  子坐标系 (AHRS 传感器安装位置)
    imu_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'gyro_link']
    )

    # ==================== 返回启动描述 ====================
    # 所有节点将被 ROS 2 launch 系统按照配置并行启动
    return LaunchDescription([
        stm32_node,    # STM32 串口通信 (传感器数据 + 控制指令)
        ahrs_node,     # FDILink AHRS 驱动 (IMU/GPS/姿态)
        imu_tf_node,   # 静态 TF (base_link → gyro_link)
        ekf_node       # EKF 状态估计融合
    ])
