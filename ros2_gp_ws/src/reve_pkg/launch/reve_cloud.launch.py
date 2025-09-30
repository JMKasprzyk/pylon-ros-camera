from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # --- hardcoded defaults ---
    # bag_path = '~/Desktop/4Drad-3Dlid-slam/datasets/raw_bags/rosbag2_2024_10_03-15_54_50'
    # detection_list_topic = '/radar_front/detection_list'
    # cloud_out_topic = '/reve/point_cloud'
    params_file = os.path.join(
        get_package_share_directory('reve_pkg'),
        'config',
        'reve_params.yaml'
    )

    # 1) Play the bag (loop, publish /clock, only needed topics)
    bag_play = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'play', 
            '/home/twizylaptop/Desktop/4Drad-3Dlid-slam/datasets/raw_bags/rosbag2_2024_10_03-15_54_50',
            '--loop', '--clock',
            '--topics',
            '/radar_front/detection_list',
            '/tf', '/tf_static'
        ],
        output='screen'
    )

    # 2) Start the Component Container
    container = ComposableNodeContainer(
        name='reve_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',   # multi-threaded
        output='screen',
        emulate_tty=True,
        arguments=['--ros-args', '-p', 'use_sim_time:=true'],
        composable_node_descriptions=[
            ComposableNode(
                package='reve_pkg',
                plugin='reve_pkg::EgoVelocityEstimatorNode',
                name='reve_ego_velocity_node',
                parameters=[
                    params_file,
                    {
                        'detection_list_topic': '/radar_front/detection_list',
                        'cloud_out_topic': '/reve/point_cloud',
                        'ego_velocity_topic' : '/reve/ego_vel_cov',
                        'inlier_cloud_out_topic' : '/reve/inliers_cloud'
                    }
                ]
            )
        ],
    )

    # 3) Launch RViz 
    rviz = ExecuteProcess(
        cmd=[
            'rviz2',
            '--ros-args', '-p', 'use_sim_time:=true'
        ],
        output='screen'
    )

    return LaunchDescription([
        bag_play,
        container,
        rviz
    ])
