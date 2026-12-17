from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='perception_system',
            executable='perception_system_node',
            # name='perception_system',
            output='screen',
            parameters=[{
                'test': True,
                # Which board: a name in config/profiles/ or a path to a profile .yaml
                'profile': 'taskboard',
                # 'images_path': '/home/atu-2/robothon/src/perception_system/images/',
                'weight_path': 'path to best.pt',
                'labels_path': 'path to weights/dataset.yaml'
            }],
        )
    ])
