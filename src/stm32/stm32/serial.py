#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
STM32 串口通信 ROS 2 节点 (robot_localization 融合适配版)
核心功能：
1. 【接收】读取 STM32 发来的传感器原始数据（欧拉角、深度、DVL速度）。
2. 【转换】将欧拉角转换为四元数，并为所有数据附带“时间戳”和“协方差置信度”。
3. 【发布】发布为 EKF 算法支持的标准消息 (Imu, Pose, Twist)。
4. 【发送】订阅 ROS 2 规划节点的 8 轴推进器控制量，下发给 STM32。
"""

import rclpy
from rclpy.node import Node
import time
import serial
import threading
import math # 【新增】用于计算欧拉角到四元数的三角函数 (sin, cos)

from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Float32MultiArray

# ==================== EKF 融合专属消息类型 ====================
# Imu: 包含姿态(四元数)、角速度、线加速度及其协方差
from sensor_msgs.msg import Imu
# PoseWithCovarianceStamped: 包含绝对位置(XYZ)、姿态及其协方差
from geometry_msgs.msg import PoseWithCovarianceStamped
# TwistWithCovarianceStamped: 包含线速度(Vx,Vy,Vz)、角速度及其协方差
from geometry_msgs.msg import TwistWithCovarianceStamped

def euler_to_quaternion(roll, pitch, yaw):
    """
    数学辅助函数：将欧拉角（弧度制）转换为四元数 (x, y, z, w)。
    原因：ROS 2 和 robot_localization 底层运算严格要求使用无奇异点(万向节死锁)的四元数。
    """
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    
    q_w = cr * cp * cy + sr * sp * sy
    q_x = sr * cp * cy - cr * sp * sy
    q_y = cr * sp * cy + sr * cp * sy
    q_z = cr * cp * sy - sr * sp * cy
    return q_x, q_y, q_z, q_w

class STM32SerialNode(Node):
    def __init__(self, node_name):
        super().__init__(node_name)
        
        # ==================== 1. 参数声明 ====================
        self.declare_parameter('port', '/dev/ttyUSB1')       # 串口路径
        self.declare_parameter('baudrate', 115200)           # 波特率
        self.declare_parameter('auto_reconnect', True)       # 开启断线重连
        self.declare_parameter('reconnect_interval', 2.0)    # 重连间隔(秒)
        
        # 【关键参数】frame_id 决定了这些数据在 TF 坐标树中的物理位置
        # 通常 IMU 和 DVL 是固定在机器人本体上的，所以用 'base_link'
        self.declare_parameter('frame_id', 'base_link') 
        
        # ==================== 2. 全局变量与锁 ====================
        self.ser = None
        self.serial_lock = threading.RLock()                 # 多线程读写锁，防止串口读写冲突导致崩溃
        self.running = True
        self.last_reconnect_time = 0
        
        # 初始化串口连接
        if not self.connect_serial():
            self.get_logger().error("串口连接失败，将尝试自动重连")
        
        # ==================== 3. 订阅与发布器定义 ====================
        
        # 【订阅】上位机发来的推力数组 (长度必须为8)
        self.control_subscriber = self.create_subscription(
            Float32MultiArray, 
            '/auv/control/thrusters',
            self.send_control_command,
            10
        )   
        
        # 【发布】使用带协方差的 Stamped 消息，专为 EKF 准备
        self.imu_pub   = self.create_publisher(Imu, '/auv/state/imu', 10)       
        self.depth_pub = self.create_publisher(PoseWithCovarianceStamped, '/auv/state/depth', 10)       
        self.dvl_pub   = self.create_publisher(TwistWithCovarianceStamped, '/auv/state/dvl_speed', 10)   
        
        # ==================== 4. 线程与定时器 ====================
        self.heartbeat_timer = self.create_timer(5.0, self.check_connection)
        self.add_on_set_parameters_callback(self.parameters_callback)
        
        # 启动后台读串口线程
        self.receive_thread = threading.Thread(
            target=self.read_serial_data_thread,                            
            daemon=True,
            name="ReceiveThread"
        )
        self.receive_thread.start()
        
        self.get_logger().info(f'{node_name} 初始化完成，EKF 融合消息已就绪...')

    # ==================== 串口写逻辑 ====================
    def send_control_command(self, msg):
        """将 ROS 话题传来的 8 个控制量，打包成字符串发给 STM32"""
        if len(msg.data) != 8:
            self.get_logger().warn(f"控制数据长度错误！期望 8 个，实际收到 {len(msg.data)} 个")
            return

        if not self.check_serial_connection():
            if not self.try_reconnect():
                return False
        
        try:
            # 格式化下发命令 (保留两位小数)，结尾加 \r\n 供 STM32 识别
            cmd = f"#,{msg.data[0]:.2f},{msg.data[1]:.2f},{msg.data[2]:.2f},{msg.data[3]:.2f},{msg.data[4]:.2f},{msg.data[5]:.2f},{msg.data[6]:.2f},{msg.data[7]:.2f},*\r\n"
            
            with self.serial_lock: # 加锁防止读线程抢占
                if self.ser and self.ser.is_open:
                    self.ser.write(cmd.encode('utf-8'))
                    self.ser.flush()
                    return True
                else:
                    return False
        except Exception as e:
            self.get_logger().error(f'发送控制命令异常: {e}')
            return False

    # ==================== 核心：数据解析与 EKF 格式化 ====================

    # Raspberry_Serial_Printf("$,%f,P,%f,R,%f,Y,%f,D,%f,X,%f,Y,%f,Z,E*\r\n",
    # Pitch_HMR,Roll_HMR,Yaw_HMR,ISD_Depth,DVL_Kalman_X_Speed,DVL_Kalman_Y_Speed,DVL_Kalman_Z_Speed);
    def process_stm32_data(self, data_str):
        """解析 STM32 发来的字符串，赋予时间戳和协方差后发布"""
        try:
            parts = data_str.split(',')
            
            # 校验数据包头 ($) 和包尾 (E*)，以及字段数量
            if len(parts) >= 16 and parts[0] == '$' and parts[15] == 'E*':
                
                # 【重要】：ROS 2 里的角度必须是弧度制 (Radian)！
                # 假设 STM32 发来的是角度制 (Degree)，这里乘以 (math.pi/180) 转换为弧度
                # 如果 STM32 内部已经算好了弧度发过来，请把 `* (math.pi / 180.0)` 删掉！
                pitch = float(parts[1]) * (math.pi / 180.0)
                roll  = float(parts[3]) * (math.pi / 180.0)
                yaw   = float(parts[5]) * (math.pi / 180.0)
                
                depth = float(parts[7])
                dvl_x = float(parts[9])
                dvl_y = float(parts[11])
                dvl_z = float(parts[13])

                # 【核心】：获取当前精确时间戳。融合算法必须靠时间戳把各个传感器的数据在时间轴上对齐。
                current_time = self.get_clock().now().to_msg()
                frame_id = self.get_parameter('frame_id').value

                # ---------------- 1. 组装 IMU 消息 ----------------
                imu_msg = Imu()
                imu_msg.header.stamp = current_time
                imu_msg.header.frame_id = frame_id
                
                # 欧拉角 -> 四元数
                qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)
                imu_msg.orientation.x = qx
                imu_msg.orientation.y = qy
                imu_msg.orientation.z = qz
                imu_msg.orientation.w = qw
                
                # 姿态置信度矩阵 (3x3)。对角线上的值代表方差，值越小(如0.01)代表越信任该数据。
                imu_msg.orientation_covariance = [0.01, 0.0, 0.0, 
                                                  0.0, 0.01, 0.0, 
                                                  0.0, 0.0, 0.01]
                                                  
                # 【关键技巧】：因为 STM32 没有发原始角速度和线加速度
                # 根据 ROS 规范，将协方差数组的第一项设为 -1.0，EKF 就会自动忽略这部分数据，防止报错。
                imu_msg.angular_velocity_covariance[0] = -1.0
                imu_msg.linear_acceleration_covariance[0] = -1.0
                
                self.imu_pub.publish(imu_msg)

                # ---------------- 2. 组装深度消息 (Pose) ----------------
                depth_msg = PoseWithCovarianceStamped()
                depth_msg.header.stamp = current_time
                
                # 【注意】：绝对位置的参考系必须是世界坐标系，一般用 "odom" 或 "map"
                depth_msg.header.frame_id = "odom" 
                
                # 将深度放进位置的 Z 轴
                depth_msg.pose.pose.position.z = depth
                
                # 这是一个 6x6 的协方差矩阵(包含 xyz 和 roll,pitch,yaw)。
                # 索引 14 刚好对应的是 Z 轴位置(深度)的方差。0.05 表示有一点点测量误差。
                depth_msg.pose.covariance[14] = 0.05
                
                self.depth_pub.publish(depth_msg)

                # ---------------- 3. 组装 DVL 速度消息 (Twist) ----------------
                dvl_msg = TwistWithCovarianceStamped()
                dvl_msg.header.stamp = current_time
                dvl_msg.header.frame_id = frame_id
                
                # 将 DVL 速度放进线速度的 x, y, z
                dvl_msg.twist.twist.linear.x = dvl_x
                dvl_msg.twist.twist.linear.y = dvl_y
                dvl_msg.twist.twist.linear.z = dvl_z
                
                # 6x6 协方差矩阵。索引 0, 7, 14 分别对角线上的 Vx, Vy, Vz
                dvl_msg.twist.covariance[0]  = 0.01  # X方向速度置信度
                dvl_msg.twist.covariance[7]  = 0.01  # Y方向速度置信度
                dvl_msg.twist.covariance[14] = 0.01  # Z方向速度置信度
                
                self.dvl_pub.publish(dvl_msg)

            else:
                self.get_logger().warn(f"数据格式不匹配或缺失: {data_str}")
                    
        except ValueError as ve:
            self.get_logger().warn(f"数据转换浮点数失败: {ve} | 原始串: {data_str}")
        except Exception as e:
            self.get_logger().error(f'处理STM32数据失败: {e}')

    # ==================== 串口底层读与重连逻辑 ====================
    def parse_serial_data(self, data):
        """字节流初步解码并滤除空数据"""
        try:
            data_str = data.decode('utf-8', errors='ignore').strip()
            if not data_str:
                return

            if data_str.startswith('$') and data_str.endswith('E*'):
                self.process_stm32_data(data_str)
            else:
                self.get_logger().debug(f'收到其他格式数据: {data_str}')
                
        except Exception as e:
            self.get_logger().error(f'原始数据解析失败: {e}')

    def parameters_callback(self, params):
        for param in params:
            if param.name == 'port': 
                self.get_logger().info(f"端口变更: {param.value}")
        return SetParametersResult(successful=True)

    def connect_serial(self):
        with self.serial_lock: 
            port = self.get_parameter('port').value
            baud = self.get_parameter('baudrate').value
            try:
                self.disconnect_serial() 
                self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.1)
                return self.ser.is_open
            except Exception as e:
                self.get_logger().error(f'连接异常: {e}')
                return False
    
    def disconnect_serial(self):
        if self.ser:
            try: self.ser.close()
            except: pass
            self.ser = None
    
    def check_serial_connection(self):
        with self.serial_lock:
            return self.ser is not None and self.ser.is_open
    
    def try_reconnect(self):
        if not self.get_parameter('auto_reconnect').value: return False
        
        if (time.time() - self.last_reconnect_time) < self.get_parameter('reconnect_interval').value:
            return False
            
        self.last_reconnect_time = time.time()
        return self.connect_serial()
    
    def check_connection(self):
        if not self.check_serial_connection():
            self.try_reconnect()

    def read_serial_data_thread(self):
        """后台死循环盯紧串口数据"""
        buffer = bytearray() 
        while self.running and rclpy.ok():
            try:
                if not self.check_serial_connection():
                    time.sleep(1.0)
                    continue
                
                with self.serial_lock:
                    if self.ser and self.ser.in_waiting > 0:
                        buffer.extend(self.ser.read(self.ser.in_waiting))
                
                # 靠换行符 '\n' 切割完整的数据包，防止数据粘包或半包
                while b'\n' in buffer:
                    idx = buffer.index(b'\n')   
                    packet = buffer[:idx]       
                    buffer = buffer[idx+1:]     
                    
                    if packet:
                        self.parse_serial_data(packet) 
                        
                time.sleep(0.001) # 让出 CPU 执行权
            except Exception as e:
                self.get_logger().error(f'接收异常: {e}')
                time.sleep(1.0) 

    def on_shutdown(self):
        self.running = False 
        if self.receive_thread.is_alive():
            self.receive_thread.join(timeout=2.0)
        self.disconnect_serial()

def main():
    rclpy.init()
    node = STM32SerialNode('stm32_serial_node')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.on_shutdown()
        rclpy.shutdown()

if __name__ == '__main__':
    main()