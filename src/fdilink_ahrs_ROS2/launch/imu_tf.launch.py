from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    imu_tf = Node(
        package="fdilink_ahrs",
        executable="imu_tf_node",  # ✅ 修改点 1：取消了注释，并将 node_executable 改为严格的 executable
        name="imu_tf_node",        # ✅ 建议添加：指定节点运行时的名称
        output="screen",           # ✅ 建议添加：让节点的打印信息输出到终端，方便调试
        parameters=[{
            'imu_topic': '/imu',
            'world_frame_id': '/world',
            'imu_frame_id': '/gyro_link',
            'position_x': 1,     # 坐标参数建议写成浮点数
            'position_y': 1,
            'position_z': 1,
        }],
    )

    launch_description = LaunchDescription([imu_tf])
    return launch_description
