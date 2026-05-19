import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 指向你的 ekf 配置文件路径 (请把 'your_package_name' 换成你实际存放 yaml 的包名)
    ekf_config_path = os.path.join(
        get_package_share_directory('stm32'),
        'config',
        'auv_ekf.yaml'
    )

    # 1. 启动 STM32 节点 (Python)
    stm32_node = Node(
        package='stm32', 
        executable='serial',
        name='serial',
        output='screen',
        parameters=[{
            'port': '/dev/ttyUSB1',  # 👈 假设 IMU 占用了别名，这里强行把 STM32 扔到 ttyUSB1！
            'baudrate': 115200
        }]
    )
    # 2. 启动 FDILink AHRS 节点 (C++)
    ahrs_node = Node(
        package='fdilink_ahrs', # 这是你 C++ 节点所在的包名
        executable='ahrs_driver_node',
        name='ahrs_bringup',
        output='screen',
        parameters=[{'if_debug_': False,
            'serial_port_':'/dev/wheeltec_FDI_IMU_GNSS',
            'serial_baud_':921600,
            'imu_topic':'/imu',
            'imu_frame_id_':'gyro_link',
            'mag_pose_2d_topic':'/mag_pose_2d',
            'Magnetic_topic':'/magnetic',
            'Euler_angles_topic':'/euler_angles',
            'gps_topic':'/gps/fix',
            'twist_topic':'/system_speed',
            'NED_odom_topic':'/NED_odometry',
            'device_type_':1}],
        
    )
    # 3. 启动 EKF 融合节点
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path],
        remappings=[
            ('odometry/filtered', '/auv/odometry')
        ]
    )

    # 4. 发布静态 TF：告诉系统 FDILink 安装在机器人本体的什么位置
    # 参数顺序: x y z yaw pitch roll parent_frame child_frame
    # 假设 AHRS 刚好安装在重心，那就全填 0
    imu_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'gyro_link']
    )

    return LaunchDescription([
        stm32_node,
        ahrs_node,
        imu_tf_node,
        ekf_node
    ])