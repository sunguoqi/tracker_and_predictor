import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('autoware_tracker')

    # Config file path
    config_file = os.path.join(pkg_dir, 'config', 'params.yaml')
    print("config_file 配置文件路径： {}".format(config_file))

    # RViz config file path
    rviz_config = os.path.join(pkg_dir, 'launch', 'rviz.rviz')
    print("rviz 配置文件路径： {}".format(rviz_config))

    return LaunchDescription([
        # RViz node
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen'
        ),

        # IMM UKF PDA tracker node
        Node(
            package='autoware_tracker',
            executable='imm_ukf_pda',
            name='imm_ukf_pda',
            parameters=[config_file],
            output='screen'
        ),

        # Visualization node
        Node(
            package='autoware_tracker',
            executable='visualize_detected_objects',
            name='ukf_track_visualization',
            parameters=[config_file],
            output='screen'
        ),
        
        # Naive motion predict node
        # Node(
        #     package='autoware_tracker',
        #     executable='naive_motion_predict',
        #     name='naive_motion_predict',
        #     parameters=[config_file],
        #     output='screen'
        # ),
    ])
