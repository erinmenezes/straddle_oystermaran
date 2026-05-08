


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
import os
import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory
import vrx_gz.launch


parameters_file = os.path.join(get_package_share_directory('vrx_gz'),'config', 'flippy.yaml')

def launch(context, *args, **kwargs):
    config_file = LaunchConfiguration('config_file').perform(context)
    world_name = LaunchConfiguration('world').perform(context)
    sim_mode = LaunchConfiguration('sim_mode').perform(context)
    bridge_competition_topics = LaunchConfiguration(
        'bridge_competition_topics').perform(context).lower() == 'true'
    robot = LaunchConfiguration('robot').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    robot_urdf = LaunchConfiguration('urdf').perform(context)
    gz_paused = LaunchConfiguration('paused').perform(context).lower() == 'true'
    competition_mode = LaunchConfiguration('competition_mode').perform(context).lower() == 'true'
    extra_gz_args = LaunchConfiguration('extra_gz_args').perform(context)

    launch_processes = []

    models = []
    world_name, ext = os.path.splitext(world_name)
    launch_processes.extend(vrx_gz.launch.simulation(world_name, headless, 
                                                     gz_paused, extra_gz_args))
    world_name_base = os.path.basename(world_name)
    launch_processes.extend(vrx_gz.launch.spawn(sim_mode, world_name_base, models, robot))

    if (sim_mode == 'bridge' or sim_mode == 'full') and bridge_competition_topics:
        launch_processes.extend(vrx_gz.launch.competition_bridges(world_name_base, competition_mode))
        
    return launch_processes

# sdf_file = 'model.sdf' # doesn't work bc of urdf vs sdf 
# sdf_dir = os.path.join(get_package_share_directory('vrx_gz'), 'models', 'oyster_basket_skinny')
# flippy_dir = os.path.join(get_package_share_directory('vrx_gz'), 'models')
# with open(os.path.join(sdf_dir, sdf_file), 'r') as f:
#     sdf_contents = f.read().replace('<uri>', f'<uri>model://{flippy_dir}/')

def addBasketBridges():
    output = []
    for c in range(1,4):
        for r in range(1,7):
            output.append(
                launch_ros.actions.Node(
                    package='ros_gz_bridge',
                    executable='parameter_bridge',
                    arguments=[f'/model/basket_array/model/basket_{r}_{c}/pose@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V'],
                    output='screen'
                )
            )
    print('len output', len(output))
    return output


    
def generate_launch_description():
    description = [
        # Launch Arguments
        DeclareLaunchArgument(
            'world',
            default_value='sydney_regatta',
            description='Name of world'),
        DeclareLaunchArgument(
            'sim_mode',
            default_value='full',
            description='Simulation mode: "full", "sim", "bridge".'
                        'full: spawns robot and launch ros_gz bridges, '
                        'sim: spawns robot only, '
                        'bridge: launch ros_gz bridges only.'),
        DeclareLaunchArgument(
            'bridge_competition_topics',
            default_value='True',
            description='True to bridge competition topics, False to disable bridge.'),
        DeclareLaunchArgument(
            'config_file',
            default_value='',
            description='YAML configuration file to spawn'),
        DeclareLaunchArgument(
            'robot',
            default_value='',
            description='Name of robot to spawn if specified. '
                        'This must match one of the robots in the config_file'),
        DeclareLaunchArgument(
            'headless',
            default_value='False',
            description='True to run simulation headless (no GUI). '),
        DeclareLaunchArgument(
            'urdf',
            default_value='', # default is '', erin changed 2/20/25 
            description='URDF file of the wam-v model. '),
        DeclareLaunchArgument(
            'paused',
            default_value='True',
            description='True to start the simulation paused. '),
        DeclareLaunchArgument(
            'competition_mode',
            default_value='False',
            description='True to disable debug topics. '),
        DeclareLaunchArgument(
            'extra_gz_args',
            default_value='',
            description='Additional arguments to be passed to gz sim. '),


        OpaqueFunction(function=launch),

        # launch_ros.actions.Node(
        #     package='robot_state_publisher',
        #     executable='robot_state_publisher',
        #     name='robot_state_publisher',
        #     output='screen',
        #     parameters=[{'robot_description': sdf_contents}],
        #     arguments=[os.path.join(sdf_dir, sdf_file)]
        # ),

        # Bridges

        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/model/flippy/pose@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V'],
            output='screen'
        ),

        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/model/flippy_twoThrusters/pose@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V'],
            output='screen'
        ),

        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/flippy/thrusters/back_left/thrust@std_msgs/msg/Float64@gz.msgs.Double'],
            output='screen'
        ),

        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/flippy/thrusters/back_right/thrust@std_msgs/msg/Float64@gz.msgs.Double'],
            output='screen'
        ),

        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/flippy/thrusters/front_left/thrust@std_msgs/msg/Float64@gz.msgs.Double'],
            output='screen'
        ),

        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/flippy/thrusters/front_right/thrust@std_msgs/msg/Float64@gz.msgs.Double'],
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


        # launch_ros.actions.Node(
        #     package='planner', 
        #     executable='basket_path',
        #     output='screen'
        # ),
        # launch_ros.actions.Node(
        #     package='planner', 
        #     executable='los_planner',
        #     output='screen'
        # ),
        # launch_ros.actions.Node(
        #     package='control', 
        #     executable='vel_pid',
        #     output='screen'
        # ),
        
        # launch_ros.actions.Node(
        #     package='visualizations', 
        #     executable='visualizer',
        #     output='screen'
        # ),

        # parameters=[{'num_baskets': NUM_BASKETS}] 

        # launch_ros.actions.Node(
        #     package='ros_gz_bridge',
        #     executable='parameter_bridge',
        #     arguments=['/model/basket_array/pose@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V'],
        #     output='screen'
        # ),

        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/model/basket_array/pose@geometry_msgs/msg/PoseStamped@gz.msgs.Pose'],
            output='screen'
        ),



        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/model/basket1/pose@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V'],
            output='screen'
        ),

        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/model/basket2/pose@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V'],
            output='screen'
        ),

        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/model/basket3/pose@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V'],
            output='screen'
        ),


        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/flippy/left_contact@ros_gz_interfaces/msg/Contacts@gz.msgs.Contacts'],
            output='screen'
        ),

        launch_ros.actions.Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/flippy/right_contact@ros_gz_interfaces/msg/Contacts@gz.msgs.Contacts'],
            output='screen'
        )




    ]
    bridges = addBasketBridges()
    print(bridges)
    print('len bridges', len(bridges))
    print()
    description.extend(bridges)
    # print(description)

    ld = LaunchDescription(description)
    return ld
