import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode


def generate_launch_description():
    config = os.path.join(get_package_share_directory('auv_vision'), 'config', 'vision.yaml')
    detectors = (
        ('arrow_detector', 'black_arrow'),
        ('yellow_detector', 'yellow_marker'),
        ('square_detector', 'black_square'),
        ('line_detector', 'guide_line'),
    )
    return LaunchDescription([
        LifecycleNode(package='auv_vision', executable='vision_node', name=name,
            namespace='auv/vision', output='screen', parameters=[config, {'detector_type': kind}])
        for name, kind in detectors
    ])
