import os

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # ---------------------------------------------------------
    # Launch arguments
    # ---------------------------------------------------------

    default_world = os.path.expanduser(
        '~/development/airspeeder_ws/'
        'simulation/worlds/bend_parallel_equal_speed.sdf'
    )

    world = LaunchConfiguration('world')
    enable_acceleration = LaunchConfiguration('enable_acceleration')
    record_prediction_errors = LaunchConfiguration('record_prediction_errors')

    # ---------------------------------------------------------
    # Gazebo
    # ---------------------------------------------------------

    gazebo = ExecuteProcess(
        cmd=[
            'gz',
            'sim',
            world,
            '--render-engine',
            'ogre',
            '--gui-config',
            os.path.expanduser(
                '~/development/airspeeder_ws/'
                'simulation/gui/bend_gui.config'
            ),
        ],
        output='screen'
    )

    # ---------------------------------------------------------
    # Gazebo -> ROS 2 bridge
    # ---------------------------------------------------------

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='two_vehicle_bridge',
        arguments=[
            '/world/airspeeder_test/clock'
            '@rosgraph_msgs/msg/Clock'
            '[gz.msgs.Clock',

            '/test_vehicle_1/pose'
            '@geometry_msgs/msg/PoseArray'
            '[gz.msgs.Pose_V',

            '/test_vehicle_2/pose'
            '@geometry_msgs/msg/PoseArray'
            '[gz.msgs.Pose_V',
        ],
        remappings=[
            ('/world/airspeeder_test/clock', '/clock'),
        ],
        output='screen'
    )

    # ---------------------------------------------------------
    # Acceleration scenario: optional command bridge and controller
    # ---------------------------------------------------------

    acceleration_command_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='acceleration_command_bridge',
        arguments=[
            '/test_vehicle_1/cmd_vel'
            '@geometry_msgs/msg/Twist'
            ']gz.msgs.Twist',
        ],
        condition=IfCondition(enable_acceleration),
        output='screen'
    )

    acceleration_controller = Node(
        package='airspeeder_core',
        executable='acceleration_controller',
        name='acceleration_controller',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(enable_acceleration),
        output='screen'
    )

    # ---------------------------------------------------------
    # Vehicle 1 state adapter
    # ---------------------------------------------------------

    vehicle_1_state_adapter = Node(
        package='airspeeder_core',
        executable='gazebo_state_adapter',
        name='vehicle_1_state_adapter',
        parameters=[{
            'use_sim_time': True,            
            'input_pose_topic': '/test_vehicle_1/pose',
            'output_state_topic': '/vehicle_1/state',
            'vehicle_name': 'vehicle_1',
        }],
        output='screen'
    )

    # ---------------------------------------------------------
    # Vehicle 2 state adapter
    # ---------------------------------------------------------

    vehicle_2_state_adapter = Node(
        package='airspeeder_core',
        executable='gazebo_state_adapter',
        name='vehicle_2_state_adapter',
        parameters=[{
            'use_sim_time': True,
            'input_pose_topic': '/test_vehicle_2/pose',
            'output_state_topic': '/vehicle_2/state',
            'vehicle_name': 'vehicle_2',
        }],
        output='screen'
    )

    # ---------------------------------------------------------
    # Vehicle 1 trajectory predictor
    # ---------------------------------------------------------

    vehicle_1_trajectory_predictor = Node(
        package='airspeeder_core',
        executable='trajectory_predictor',
        name='vehicle_1_trajectory_predictor',
        parameters=[{
            'use_sim_time': True,
            'input_state_topic': '/vehicle_1/state',
            'output_trajectory_topic':
                '/vehicle_1/predicted_trajectory',
            'vehicle_name': 'vehicle_1',
            'prediction_horizon': 3.0,
            'prediction_step': 0.5,
        }],
        output='screen'
    )

    # ---------------------------------------------------------
    # Vehicle 2 trajectory predictor
    # ---------------------------------------------------------

    vehicle_2_trajectory_predictor = Node(
        package='airspeeder_core',
        executable='trajectory_predictor',
        name='vehicle_2_trajectory_predictor',
        parameters=[{
            'use_sim_time': True,
            'input_state_topic': '/vehicle_2/state',
            'output_trajectory_topic':
                '/vehicle_2/predicted_trajectory',
            'vehicle_name': 'vehicle_2',
            'prediction_horizon': 3.0,
            'prediction_step': 0.5,
        }],
        output='screen'
    )

    # ---------------------------------------------------------
    # Optional future-position error recorder (simulation timestamps)
    # ---------------------------------------------------------

    prediction_error_recorder = Node(
        package='airspeeder_core',
        executable='prediction_error_recorder',
        name='prediction_error_recorder',
        parameters=[{
            'use_sim_time': True,
            'output_dir': LaunchConfiguration('prediction_error_output_dir'),
            'scenario_name': LaunchConfiguration('scenario_name'),
            'evaluation_start': ParameterValue(
                LaunchConfiguration('evaluation_start'), value_type=float),
            'evaluation_end': ParameterValue(
                LaunchConfiguration('evaluation_end'), value_type=float),
        }],
        condition=IfCondition(record_prediction_errors),
        output='screen'
    )

    # ---------------------------------------------------------
    # Launch description
    # ---------------------------------------------------------

    return LaunchDescription([

        AppendEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=os.path.expanduser(
                '~/development/airspeeder_ws/simulation/models'
            ),
        ),

        DeclareLaunchArgument(
            'world',
            default_value=default_world,
            description='Path to the Gazebo world file'
        ),

        DeclareLaunchArgument(
            'enable_acceleration',
            default_value='false',
            description='Enable the simulation-time straight acceleration controller'
        ),

        DeclareLaunchArgument(
            'record_prediction_errors', default_value='false',
            description='Record predicted positions against future measured states'
        ),
        DeclareLaunchArgument(
            'prediction_error_output_dir',
            default_value=os.path.expanduser('~/.ros/airspeeder/prediction_errors'),
            description='Parent directory for unique CSV result folders'
        ),
        DeclareLaunchArgument(
            'evaluation_start', default_value='0.0',
            description='Inclusive simulation-time start for prediction issuance'
        ),
        DeclareLaunchArgument(
            'evaluation_end', default_value='0.0',
            description='Exclusive issuance end; zero means unbounded'
        ),
        DeclareLaunchArgument(
            'scenario_name', default_value='manual',
            description='Scenario label saved in evaluation metadata'
        ),

        gazebo,
        bridge,
        acceleration_command_bridge,
        acceleration_controller,

        vehicle_1_state_adapter,
        vehicle_2_state_adapter,

        vehicle_1_trajectory_predictor,
        vehicle_2_trajectory_predictor,
        prediction_error_recorder,
    ])
