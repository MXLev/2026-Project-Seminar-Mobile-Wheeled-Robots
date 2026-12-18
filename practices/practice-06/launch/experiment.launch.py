"""One fresh Webots world and one NavigateThroughPoses goal."""

import os
import signal
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown, matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterFile
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


PACKAGE = 'practice6_nav2'


def navigation_nodes(share):
    config = ParameterFile(str(share / 'config/nav2_params.yaml'), allow_substs=True)
    servers = [
        ('nav2_map_server', 'map_server'),
        ('nav2_amcl', 'amcl'),
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
    ]
    nodes = []
    for package, name in servers:
        parameters = [config]
        if name == 'map_server':
            parameters.append({'yaml_filename': str(share / 'maps/number_13.yaml')})
        nodes.append(Node(package=package, executable=name, name=name, parameters=parameters,
                          output='screen', arguments=['--ros-args', '--log-level', 'warn']))
    nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'autostart': True, 'node_names': [name for _, name in servers]}],
    ))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory(PACKAGE))
    output = Path.home() / 'practice6_runs' / datetime.now().strftime('run_%Y%m%d_%H%M%S_%f')
    webots = WebotsLauncher(
        world=str(share / 'worlds/number_13.wbt'),
        mode='realtime', gui=LaunchConfiguration('render'),
    )
    supervisor = WebotsController(
        robot_name='ground_truth_supervisor',
        parameters=[{'robot_description': str(share / 'urdf/ground_truth_supervisor.urdf'),
                     'use_sim_time': True}],
    )
    driver = WebotsController(
        robot_name='TurtleBot3Burger',
        parameters=[
            {'robot_description': str(share / 'urdf/turtlebot.urdf'),
             'set_robot_state_publisher': True, 'use_sim_time': True},
            str(share / 'config/ros2control.yaml'),
        ],
        remappings=[('/diffdrive_controller/cmd_vel', '/cmd_vel'),
                    ('/diffdrive_controller/odom', '/odom')],
    )
    state = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': '<robot name="initial"><link name="base_link"/></robot>'}],
    )
    footprint = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--frame-id', 'base_link', '--child-frame-id', 'base_footprint'],
    )
    spawn = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['diffdrive_controller', 'joint_state_broadcaster',
                   '--controller-manager-timeout', '50'],
    )
    experiment = Node(
        package=PACKAGE, executable='experiment', output='screen',
        parameters=[{'output_dir': LaunchConfiguration('output_dir')}],
    )
    show_rviz = IfCondition(LaunchConfiguration('use_rviz'))
    # RViz can crash in the Cyclone DDS receive thread on exit in the course container.
    # Keep the middleware used by Nav2 and the robot unchanged.
    rviz_env = {}
    if os.getenv('RMW_IMPLEMENTATION') == 'rmw_cyclonedds_cpp':
        rviz_env['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
    rviz = Node(
        package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz/navigation.rviz')],
        condition=show_rviz, additional_env=rviz_env,
    )

    def start_navigation(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError('Could not activate the wheel controllers')
        startup_timeout.cancel()
        return [*navigation_nodes(share), experiment]

    experiment_code = None

    def on_controller_exit(event, context):
        nonlocal experiment_code
        # Normally the supervisor closes Webots after the result has been saved.
        if context.is_shutdown:
            return []
        actions = []
        if event.action is experiment:
            experiment_code = event.returncode
            if show_rviz.evaluate(context):
                # Disconnect RViz while the publishers and simulation clock are still alive.
                actions.append(EmitEvent(event=SignalProcess(
                    signal_number=signal.SIGINT, process_matcher=matches_action(rviz))))
        actions.append(TimerAction(period=6.0, actions=[
            EmitEvent(event=Shutdown(reason=f'{event.process_name} exited'))]))
        return actions

    def on_webots_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode or experiment_code != 0:
            raise RuntimeError('Experiment failed or Webots closed before the result')
        return [EmitEvent(event=Shutdown(reason='Experiment finished'))]

    startup_timeout = TimerAction(period=90.0, actions=[
        EmitEvent(event=Shutdown(reason='Webots or controller startup timeout'))])
    return LaunchDescription([
        DeclareLaunchArgument('render', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true' if os.getenv('DISPLAY') else 'false'),
        DeclareLaunchArgument('output_dir', default_value=str(output)),
        SetParameter(name='use_sim_time', value=True),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=start_navigation)),
        RegisterEventHandler(OnProcessExit(target_action=experiment, on_exit=on_controller_exit)),
        RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=on_controller_exit)),
        RegisterEventHandler(OnProcessExit(target_action=supervisor, on_exit=on_controller_exit)),
        RegisterEventHandler(OnProcessExit(target_action=webots, on_exit=on_webots_exit)),
        startup_timeout,
        WaitForControllerConnection(target_driver=driver, nodes_to_start=[spawn]),
        state, footprint, webots, supervisor, driver, rviz,
    ])
