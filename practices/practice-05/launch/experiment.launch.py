import errno
import re
import signal
import socket
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.parse import urlsplit
from uuid import uuid4

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown, matches_action
from launch.events.process import SignalProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.utils import controller_url_prefix


PROFILES = {'standard_0': 0.0, 'standard_002': 0.02, 'standard_01': 0.1, 'tuned_0': 0.0}
PACKAGE = 'practice5_slam'


def controller_port(requested):
    host = urlsplit(controller_url_prefix()).hostname or '127.0.0.1'
    ports = range(1236, 1252) if requested == 'auto' else [int(requested)]
    for port in ports:
        errors = []
        for family, kind, protocol, _, address in socket.getaddrinfo(host, port, type=socket.SOCK_STREAM):
            with socket.socket(family, kind, protocol) as probe:
                probe.settimeout(1)
                error = probe.connect_ex(address)
            if error == 0:
                break
            errors.append(error)
        else:
            if errno.ECONNREFUSED in errors:
                return str(port)
            raise ConnectionError(f'Cannot reach Webots host {host} (socket errors {errors})')
    raise RuntimeError(f'Webots controller port is occupied on {host}. Choose another port.')


def launch_experiment(context):
    share = Path(get_package_share_directory(PACKAGE))
    profile = LaunchConfiguration('experiment').perform(context)
    bag = Path(LaunchConfiguration('bags_dir').perform(context)).expanduser().resolve() / profile
    if bag.exists():
        raise RuntimeError(f'A recording already exists at {bag}. Choose a new bags_dir to repeat.')
    bag.parent.mkdir(parents=True, exist_ok=True)
    executable_port = controller_port(LaunchConfiguration('port').perform(context))
    scene_id = 'practice5_' + uuid4().hex[:12]
    scratch = TemporaryDirectory(prefix='practice5_')
    directory = Path(scratch.name)
    (directory / 'protos').symlink_to(share / 'protos', target_is_directory=True)
    world = directory / 'number_13.wbt'
    source = (share / 'worlds/number_13.wbt').read_text()
    source, fields = re.subn(r'^(\s*encoderNoise\s+)\S+', lambda m: m[1] + str(PROFILES[profile]),
                             source, flags=re.MULTILINE)
    if fields != 1:
        raise ValueError('Expected one encoderNoise field on the robot in number_13.wbt')
    source = source.replace('name "ground_truth_supervisor"',
                            f'name "ground_truth_supervisor"\n  customData "{scene_id}"')
    world.write_text(source.replace('../protos/', './protos/'))
    params = yaml.safe_load((share / 'config/slam_toolbox_params.yaml').read_text())
    if profile == 'tuned_0':
        tuning_file = Path(LaunchConfiguration('tuning_file').perform(context))
        params['slam_toolbox']['ros__parameters'].update(yaml.safe_load(tuning_file.read_text()))
    config_path = directory / 'slam.yaml'
    config_path.write_text(yaml.safe_dump(params))
    render = IfCondition(LaunchConfiguration('render')).evaluate(context)
    clock = {'use_sim_time': True}
    webots = WebotsLauncher(world=str(world), port=executable_port, mode=LaunchConfiguration('mode'), gui=render)
    supervisor = WebotsController(robot_name='ground_truth_supervisor', port=executable_port,
                                  parameters=[dict(clock, robot_description=str(share / 'urdf/ground_truth_supervisor.urdf'))])
    driver = WebotsController(robot_name='TurtleBot3Burger', port=executable_port, parameters=[
        dict(clock, robot_description=str(share / 'urdf/turtlebot.urdf'), set_robot_state_publisher=True),
        str(share / 'config/ros2control.yaml')], remappings=[
            ('/diffdrive_controller/cmd_vel', '/cmd_vel'), ('/diffdrive_controller/odom', '/odom')])
    state_publisher = Node(package='robot_state_publisher', executable='robot_state_publisher',
                           parameters=[dict(clock, robot_description='<robot name="initial"><link name="base_link"/></robot>')])
    def static_tf(parent, child, y):
        return Node(package='tf2_ros', executable='static_transform_publisher',
                    name=f'{parent}_to_{child}', parameters=[clock],
                    arguments=['--frame-id', parent, '--child-frame-id', child, '--y', str(y)])
    spawn = Node(package='controller_manager', executable='spawner', output='screen',
                 arguments=['diffdrive_controller', 'joint_state_broadcaster', '--controller-manager-timeout', '60'])
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('slam_toolbox')) / 'launch/online_async_launch.py')),
        launch_arguments={'use_sim_time': 'true', 'slam_params_file': str(config_path)}.items())
    experiment = Node(package=PACKAGE, executable='experiment', output='screen', parameters=[clock])
    recorder = ExecuteProcess(name='record_bag', output='screen', cmd=[
        'ros2', 'bag', 'record', '--node-name', 'practice_bag', '--disable-keyboard-controls', '--use-sim-time',
        '-s', 'mcap', '--storage-preset-profile', 'zstd_fast', '-o', str(bag),
        '--qos-profile-overrides-path', str(share / 'config/bag_qos.yaml'),
        '--custom-data', 'profile=' + profile, 'encoderNoise=' + str(PROFILES[profile]), 'scene_id=' + scene_id,
        '--topics', '/clock', '/tf', '/tf_static', '/cmd_vel', '/odom', '/map'])
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz/config.rviz')],
                parameters=[clock], condition=IfCondition(LaunchConfiguration('use_rviz')))

    live_controllers = {driver, supervisor}
    finishing = False

    def interrupt(process):
        return EmitEvent(event=SignalProcess(signal_number=signal.SIGINT, process_matcher=matches_action(process)))

    def stop_recording(event, ctx):
        nonlocal finishing
        if ctx.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError('Experiment failed; see circle_experiment output')
        finishing = True
        return [interrupt(recorder)]

    def bag_closed(event, ctx):
        if ctx.is_shutdown:
            return []
        if not finishing or event.returncode not in (0, -signal.SIGINT):
            raise RuntimeError('The bag recorder stopped before the experiment was saved')
        # Keep Webots stepping until both external controllers have disconnected.
        watchdog = TimerAction(period=15.0, actions=[
            EmitEvent(event=Shutdown(reason='Controller disconnect timeout after saving the bag'))])
        return [interrupt(driver), interrupt(supervisor), watchdog]

    def controller_closed(event, ctx):
        live_controllers.discard(event.action)
        if ctx.is_shutdown:
            return []
        if not finishing:
            raise RuntimeError(f'{event.process_name} disconnected during the experiment')
        return [] if live_controllers else [EmitEvent(event=Shutdown(reason='Experiment saved'))]

    def stop_launch(event, ctx):
        if ctx.is_shutdown:
            return []
        if event.returncode not in (0, -signal.SIGINT):
            raise RuntimeError(f'{event.process_name} exited with code {event.returncode}')
        return [EmitEvent(event=Shutdown(reason=f'{event.process_name} finished'))]

    def start_slam(event, ctx):
        if ctx.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError('Failed to activate wheel controllers')
        return [slam, experiment]

    return [
        SetEnvironmentVariable('PRACTICE5_SCENE_ID', scene_id),
        SetEnvironmentVariable('PRACTICE5_ENCODER_NOISE', str(PROFILES[profile])),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda ctx: scratch.cleanup())])),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=start_slam)),
        RegisterEventHandler(OnProcessExit(target_action=experiment, on_exit=stop_recording)),
        RegisterEventHandler(OnProcessExit(target_action=recorder, on_exit=bag_closed)),
        RegisterEventHandler(OnProcessExit(target_action=webots, on_exit=stop_launch)),
        RegisterEventHandler(OnProcessExit(target_action=supervisor, on_exit=controller_closed)),
        RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=controller_closed)),
        WaitForControllerConnection(target_driver=driver, nodes_to_start=[spawn]),
        recorder, state_publisher, static_tf('base_link', 'base_footprint', 0), static_tf('world', 'map', -1.8),
        Node(package=PACKAGE, executable='scan_order', parameters=[clock]),
        webots, supervisor, driver, rviz,
    ]


def generate_launch_description():
    source = Path.home() / 'practices_ws/src/practice-05'
    default_bags = (source if (source / 'package.xml').exists() else Path.cwd()) / 'bags'
    return LaunchDescription([
        DeclareLaunchArgument('experiment', default_value='standard_0', choices=list(PROFILES)),
        DeclareLaunchArgument('mode', default_value='realtime', choices=['realtime', 'fast']),
        DeclareLaunchArgument('render', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('port', default_value='auto'),
        DeclareLaunchArgument('bags_dir', default_value=str(default_bags)),
        DeclareLaunchArgument('tuning_file', default_value=str(Path(get_package_share_directory(PACKAGE)) / 'config/tuned.yaml')),
        OpaqueFunction(function=launch_experiment),
    ])
