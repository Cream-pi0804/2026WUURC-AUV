#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
@file imu_tf.launch.py
@brief IMU 数据到 TF 坐标变换广播节点启动文件
@author 奶油糖派
@date 2026

功能说明:
单独启动 IMU TF 广播节点 (imu_tf_node)，该节点负责:
1. 订阅 /imu 话题，获取 FDILink AHRS 传感器发布的四元数姿态数据
2. 将四元数姿态封装为 geometry_msgs/TransformStamped 消息
3. 通过 tf2_ros::TransformBroadcaster 广播 world → gyro_link 的 TF 变换

启动的节点:
- imu_tf_node: IMU 姿态到 TF 坐标变换广播节点

使用方法:
    ros2 launch fdilink_ahrs imu_tf.launch.py

TF 树结构:
    world (父坐标系)
      └── gyro_link (子坐标系, 由 IMU 四元数驱动旋转)

参数说明:
    - imu_topic:       订阅的 IMU 话题名称 (默认: /imu)
    - world_frame_id:  世界参考坐标系 ID (默认: /world)
    - imu_frame_id:    IMU 传感器坐标系 ID (默认: /gyro_link)
    - position_x/y/z:  IMU 在机器人本体上的安装位置偏移 (单位: 米)
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """
    生成 LaunchDescription 对象，启动 IMU TF 广播节点。

    返回:
        LaunchDescription: 包含 IMU TF 广播节点的启动描述对象。
    """

    # ==================== IMU TF 广播节点配置 ====================
    imu_tf = Node(
        package="fdilink_ahrs",              # 功能包名称
        executable="imu_tf_node",            # ✅ 可执行文件名 (CMakeLists.txt 中定义)
        name="imu_tf_node",                  # ✅ 节点运行时名称
        output="screen",                     # ✅ 日志输出到终端 (方便调试)
        parameters=[{
            # ---- 话题与坐标系配置 ----
            'imu_topic': '/imu',             # 订阅的 IMU 数据话题
            'world_frame_id': '/world',      # 世界参考坐标系 ID (TF 父坐标系)
            'imu_frame_id': '/gyro_link',    # IMU 传感器坐标系 ID (TF 子坐标系)

            # ---- IMU 安装位置偏移 (单位: 米) ----
            # 当 IMU 未安装在机器人几何中心时，通过以下参数描述其空间偏移
            # 坐标系: X=前向, Y=左向, Z=上向 (ROS 右手法则)
            'position_x': 1,                 # X 方向偏移 (前向为正)
            'position_y': 1,                 # Y 方向偏移 (左向为正)
            'position_z': 1,                 # Z 方向偏移 (上向为正)
        }],
    )

    # ==================== 返回启动描述 ====================
    launch_description = LaunchDescription([imu_tf])
    return launch_description
