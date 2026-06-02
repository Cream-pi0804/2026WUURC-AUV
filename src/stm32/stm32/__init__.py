"""
@package stm32
@brief STM32 串口通信 ROS 2 功能包
@author 奶油糖派
@date 2026

本功能包实现了 AUV (自主水下航行器) 与 STM32 下位机之间的串口双向通信:

数据上行 (STM32 → ROS 2):
- 欧拉角 (Roll/Pitch/Yaw) → 转换为四元数 → 发布为 sensor_msgs/Imu
- 深度数据 (Depth) → 发布为 geometry_msgs/PoseWithCovarianceStamped
- DVL 速度 (Vx/Vy/Vz) → 发布为 geometry_msgs/TwistWithCovarianceStamped
- 所有消息均附带时间戳和协方差矩阵，可直接用于 robot_localization EKF 融合

数据下行 (ROS 2 → STM32):
- 订阅 /auv/control/thrusters 话题
- 将 8 轴推进器控制量打包为自定义协议帧发送给 STM32

主要模块:
- serial: STM32SerialNode ROS 2 节点主类
"""

# 导出主节点类，方便外部通过 from stm32 import STM32SerialNode 引用
from .serial import STM32SerialNode, main
