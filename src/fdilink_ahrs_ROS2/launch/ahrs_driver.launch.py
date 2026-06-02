#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
@file ahrs_driver.launch.py
@brief FDILink AHRS 传感器驱动节点启动文件
@author 奶油糖派
@date 2026

功能说明:
单独启动 FDILink AHRS 驱动节点 (ahrs_driver_node)，用于调试或独立运行场景。

启动的节点:
- ahrs_bringup: FDILink AHRS/IMU/GNSS 组合导航传感器驱动节点

使用方法:
    ros2 launch fdilink_ahrs ahrs_driver.launch.py

注意事项:
- 确保串口设备 /dev/wheeltec_FDI_IMU_GNSS 存在且具有读写权限
- 如果使用其他串口号，请修改 serial_port_ 参数
- 配合 imu_tf.launch.py 使用可获得完整的 TF 坐标变换
"""

import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# 以下为引入 IMU TF 节点的预留代码 (如需同时启动 TF 广播，取消注释)
# bringup_dir = get_package_share_directory('fdilink_ahrs')
# launch_dir = os.path.join(bringup_dir, 'launch')
# imu_tf = IncludeLaunchDescription(
#         PythonLaunchDescriptionSource(os.path.join(launch_dir, 'imu_tf.launch.py')),
# )


def generate_launch_description():
    """
    生成 LaunchDescription 对象，启动 FDILink AHRS 驱动节点。

    返回:
        LaunchDescription: 包含 AHRS 驱动节点的启动描述对象。

    节点参数说明:
        - if_debug_:       是否开启调试模式 (True 时终端输出十六进制原始数据)
        - serial_port_:    串口设备路径 (Linux 下通常为 /dev/ttyUSBx 或 udev 别名)
        - serial_baud_:    串口波特率 (FDILink 默认 921600)
        - imu_topic:       IMU 数据发布话题名
        - imu_frame_id_:   IMU 坐标系 TF ID
        - device_type_:    坐标系类型 (0=原始数据, 1=ENU 变换)
        - gps_topic:       GPS 定位数据发布话题名
        - ...              (其他话题参数见下方)
    """

    # ==================== AHRS 驱动节点配置 ====================
    ahrs_driver = Node(
        package="fdilink_ahrs",              # 功能包名称
        executable="ahrs_driver_node",       # 可执行文件名 (CMakeLists.txt 中定义)
        parameters=[{
            # ---- 调试与串口配置 ----
            'if_debug_': False,              # 调试模式开关 (生产环境务必关闭)
            'serial_port_': '/dev/wheeltec_FDI_IMU_GNSS',  # FDILink 传感器串口路径
            'serial_baud_': 921600,          # 串口波特率 (高速模式)

            # ---- IMU 话题与坐标系 ----
            'imu_topic': '/imu',             # IMU 数据发布话题
            'imu_frame_id_': 'gyro_link',    # IMU 传感器坐标系 ID

            # ---- 姿态与磁力计话题 ----
            'mag_pose_2d_topic': '/mag_pose_2d',    # 2D 磁航向角话题
            'Magnetic_topic': '/magnetic',          # 磁力计三轴原始数据话题
            'Euler_angles_topic': '/euler_angles',  # 欧拉角 (Roll/Pitch/Yaw) 话题

            # ---- GPS 与导航话题 ----
            'gps_topic': '/gps/fix',               # GPS 卫星定位话题
            'twist_topic': '/system_speed',        # 机体三维速度话题
            'NED_odom_topic': '/NED_odometry',     # NED 坐标系里程计话题

            # ---- 坐标系配置 ----
            'device_type_': 1               # 0=传感器原始坐标系, 1=ROS ENU 坐标系
        }],
        output="screen"                      # 日志输出到终端
    )

    # ==================== 组装启动描述 ====================
    launch_description = LaunchDescription()
    launch_description.add_action(ahrs_driver)

    # 如需同时启动 IMU TF 广播节点，取消下面一行的注释:
    # launch_description.add_action(imu_tf)

    return launch_description
