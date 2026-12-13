"""Gazebo camera adapter: expose common ROS camera inputs."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    prefix = f"/world/{arg('world')}/model/{arg('model')}/link/{arg('link')}/sensor/{arg('sensor')}/"
    world = arg('world')
    pose_topic = f'/world/{world}/pose/info'
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge', output='screen',
        arguments=[prefix+'image@sensor_msgs/msg/Image[gz.msgs.Image',
                   prefix+'camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'] +
                  ([pose_topic + '@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']
                   if world in ('aruco', 'aruco_moving', 'starex_moving') else []),
        remappings=[(prefix+'image', arg('image_topic')),
                    (prefix+'camera_info', arg('camera_info_topic')),
                    (pose_topic, '/pl/sim/model_poses')],
        # Publish current sensor data rather than blocking Gazebo callbacks on
        # reliable DDS readers. QoS names use the remapped ROS topic names.
        parameters=[{f'qos_overrides.{topic}.publisher.{key}': value
                     for topic in (arg('image_topic'), arg('camera_info_topic'), '/pl/sim/model_poses')
                     for key, value in (('depth', 1), ('reliability', 'best_effort'))}])
    # Keep simulation time independent of image conversion and image DDS traffic.
    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        parameters=[{'qos_overrides./clock.publisher.depth': 1,
                     'qos_overrides./clock.publisher.reliability': 'best_effort'}])
    ground_truth = []
    if world in ('aruco', 'aruco_moving', 'starex_moving'):
        ground_truth.append(Node(
            package='pl_camera', executable='sim_ground_truth', output='screen',
            parameters=[{'world': world, 'vehicle_model': arg('model')}]))
    # This ros_gz revision ignores the global CLI lazy flag. A separate YAML
    # bridge is necessary: config_file is read only when there are no CLI bridges.
    debug_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
        name='debug_image_bridge', output='screen', condition=IfCondition(LaunchConfiguration('debug_bridge')), parameters=[{
            'config_file': str(Path(get_package_share_directory('pl_camera')) / 'config/debug_bridge.yaml'),
            'subscription_heartbeat': 200,
            'qos_overrides./pl/image_proc.subscription.reliability': 'best_effort'}])
    return [debug_bridge, *ground_truth,
            *[RegisterEventHandler(OnProcessExit(target_action=node,
                 on_exit=[EmitEvent(event=Shutdown(reason='Simulation bridge exited'))]))
              for node in (bridge, clock_bridge)], clock_bridge, bridge]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('debug_bridge', default_value='true'),
        DeclareLaunchArgument('world', default_value='aruco_moving'),
        DeclareLaunchArgument('model', default_value='x500_mono_cam_down_0'),
        DeclareLaunchArgument('link', default_value='camera_link'),
        DeclareLaunchArgument('sensor', default_value='imager'),
        DeclareLaunchArgument('image_topic', default_value='/pl/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/pl/camera/camera_info'),
        OpaqueFunction(function=setup)])
