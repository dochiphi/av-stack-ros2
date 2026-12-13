import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    pkg = get_package_share_directory('av_control')
    world = os.path.join(pkg, 'worlds', 'diff_drive_50hz.sdf')
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    node_name = LaunchConfiguration('node').perform(context)

    gz_cmd = ['gz', 'sim', '-r', world] if gui else ['gz', 'sim', '-s', '-r', world]

    return [
        ExecuteProcess(cmd=gz_cmd, output='screen'),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/model/vehicle_blue/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/vehicle_blue/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry',
                '/model/vehicle_blue/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            ],
            output='screen',
        ),

        Node(package='av_control', executable=node_name, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='true opens the Gazebo window (about 30% speed)'),
        DeclareLaunchArgument('node', default_value='obstacle_stop_node',
                              description='drive_node or obstacle_stop_node'),
        OpaqueFunction(function=launch_setup),
    ])
