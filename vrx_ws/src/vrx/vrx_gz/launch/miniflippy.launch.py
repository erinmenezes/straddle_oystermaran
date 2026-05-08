


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
import os
import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory
import vrx_gz.launch


parameters_file = os.path.join(get_package_share_directory('vrx_gz'),'config', 'mini_flippy.yaml')


def generate_launch_description():
    ld = LaunchDescription([
        

        # Bridges

        # launch_ros.actions.Node(
        #     package='ros_gz_bridge',
        #     executable='parameter_bridge',
        #     arguments=['/flippy/thrusters/back_left/thrust@std_msgs/msg/Float64@gz.msgs.Double'],
        #     output='screen'
        # ),

        # launch_ros.actions.Node(
        #     package='ros_gz_bridge',
        #     executable='parameter_bridge',
        #     arguments=['/flippy/thrusters/back_right/thrust@std_msgs/msg/Float64@gz.msgs.Double'],
        #     output='screen'
        # ),

        # launch_ros.actions.Node(
        #     package='ros_gz_bridge',
        #     executable='parameter_bridge',
        #     arguments=['/flippy/thrusters/front_left/thrust@std_msgs/msg/Float64@gz.msgs.Double'],
        #     output='screen'
        # ),

        # launch_ros.actions.Node(
        #     package='ros_gz_bridge',
        #     executable='parameter_bridge',
        #     arguments=['/flippy/thrusters/front_right/thrust@std_msgs/msg/Float64@gz.msgs.Double'],
        #     output='screen'
        # ),

        # comms MQTT Publisher
        launch_ros.actions.Node(
            package='comms',
            name='mqttPub',
            executable='mqtt_publisher',
            output='screen'
        ),
        
        # Teleop
        DeclareLaunchArgument(
            'cmd_vel', 
            default_value='cmd_vel'
        ),
        
        DeclareLaunchArgument(
            'teleop_config', 
            default_value=parameters_file
        ),

        launch_ros.actions.Node(
            package='joy', 
            executable='joy_node'
        ),

        launch_ros.actions.Node(
            package='joy_teleop', 
            executable='joy_teleop',
            parameters=[LaunchConfiguration('teleop_config')]
        ),


        # video

        launch_ros.actions.Node(
            package='comms',
            name='video',
            executable='video',
            output='screen'
        ),

        launch_ros.actions.Node(
            package='comms',
            name='tagId',
            executable='tag_pose_publisher',
            output='screen'
        ),



    ])
    # ld.append(addBasketBridges())
    return ld
