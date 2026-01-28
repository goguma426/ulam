from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    namespace_arg = DeclareLaunchArgument('namespace', default_value='ulam', description='namespace')
    node_name_arg = DeclareLaunchArgument('node_name', default_value='localizer_node', description='node name')
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='false', description='Use simulation clock if true')
    config_yaml_arg = DeclareLaunchArgument('config_yaml', default_value='config/config.yaml', description='Config yaml file')
    map_frame_arg = DeclareLaunchArgument('map_frame', default_value='map', description='Map frame')
    odom_frame_arg = DeclareLaunchArgument('odom_frame', default_value='odom', description='Odometry frame')
    lidar_frame_arg = DeclareLaunchArgument('lidar_frame', default_value='laser_scanner_link', description='Lidar frame')
    imu_frame_arg = DeclareLaunchArgument('imu_frame', default_value='imu_link', description='IMU frame')
    base_frame_arg = DeclareLaunchArgument('base_frame', default_value='base_link', description='Base frame')
    log_level_arg = DeclareLaunchArgument('log_level', default_value='info', description='Log level')

    localizer_node = Node(
        package='ulam',
        namespace=LaunchConfiguration('namespace'),
        name=LaunchConfiguration('node_name'),
        executable='ulam_localizer_node',
        # prefix=['gdb -ex run --args'],
        output='screen',
        emulate_tty=True,
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level'), '--disable-rosout-logs'],
        parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'config_yaml': LaunchConfiguration('config_yaml'),
                'map_frame': LaunchConfiguration('map_frame'),
                'odom_frame': LaunchConfiguration('odom_frame'),
                'lidar_frame': LaunchConfiguration('lidar_frame'),
                'imu_frame': LaunchConfiguration('imu_frame'),
                'base_frame': LaunchConfiguration('base_frame'),
        }],
        remappings = [('/point_cloud', '/hesai/pandar'), ('/imu/data', '/alphasense_driver_ros/imu')]
    )

    return LaunchDescription([
        namespace_arg,
        node_name_arg,
        use_sim_time_arg,
        config_yaml_arg,
        map_frame_arg,
        odom_frame_arg,
        lidar_frame_arg,
        imu_frame_arg,
        base_frame_arg,
        log_level_arg,
        localizer_node,
    ])