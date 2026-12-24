"""Launch the local bench, or only Part A TF for an existing simulation."""
from pathlib import Path
from secrets import randbits
from tempfile import TemporaryDirectory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from bearing_workcell.fixture import gazebo_arm, robot, world
from bearing_workcell.settings import BENCH, CFG, VISION, local_only, timeout


def resolve_spawn_seed(value, route_feed):
    """Draw once per mixed world. Keep automatic seeds exact in JSON consumers."""
    if value == 'auto':
        return randbits(53) if route_feed else -1
    seed = int(value)
    if not -1 <= seed < 2**63 or (seed != -1 and not route_feed):
        raise ValueError('Use auto, -1 for fixed entry or a nonnegative route_feed seed')
    return seed


def setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    tf_only = LaunchConfiguration('tf_only').perform(context) == 'true'
    belt = LaunchConfiguration('belt_camera').perform(context) == 'true'
    table_tf = LaunchConfiguration('publish_table_tf').perform(context)
    publish_table = not tf_only if table_tf == 'auto' else table_tf == 'true'

    def frames():
        urdf = robot(publish_table_tf=publish_table, belt_camera=belt)
        return Node(package='robot_state_publisher', executable='robot_state_publisher',
                    namespace='so101', parameters=[{'use_sim_time': True,
                        'robot_description': ParameterValue(urdf, value_type=str)}])

    if tf_only:
        if mode != 'sim':
            raise ValueError('TF-only launch requires mode:=sim')
        return [frames()]

    local_only()
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    hil = LaunchConfiguration('hil').perform(context) == 'true'
    native = LaunchConfiguration('native_inspection').perform(context) == 'true'
    if native and (mode != 'sim' or not hil):
        raise ValueError('Native inspection needs a simulated HIL bench')
    part = LaunchConfiguration('part').perform(context)
    count = int(LaunchConfiguration('trial_picks').perform(context))
    route_fixture = LaunchConfiguration('route_fixture').perform(context) == 'true'
    route_feed = LaunchConfiguration('route_feed').perform(context) == 'true'
    spawn_seed = resolve_spawn_seed(LaunchConfiguration('spawn_seed').perform(context), route_feed)
    if route_feed and not (route_fixture and native):
        raise ValueError('Mixed conveyor requires route_fixture and native_inspection')
    if route_fixture and (mode != 'sim' or count or not hil):
        raise ValueError('Route fixture requires sim, hil:=true and trial_picks:=0')
    # 'suction' is retained as a launch alias only. All modes share the team grid.
    use_mesh = LaunchConfiguration('tray').perform(context) != 'reference'
    if count and (mode != 'sim' or part != '608ZZ' or not hil or not use_mesh):
        raise ValueError('Handoff trial needs sim, 608ZZ, hil:=true and tray:=team')
    cell = Node(package='bearing_workcell', executable='cell', output='screen',
                parameters=[{'use_sim_time': mode == 'sim', 'mode': mode, 'compressed': hil, 'part': part,
                             'trial_picks': count, 'route_feed': route_feed, 'spawn_seed': spawn_seed}],
                on_exit=Shutdown(reason='Part A cell stopped'))
    if mode == 'mock':
        return [cell]
    if mode != 'sim' or hil and not VISION['hil_use_compressed']:
        raise ValueError('Unsupported mode or disabled compressed transport')
    temp = TemporaryDirectory(prefix='bearing-bench-')
    scene = Path(temp.name) / 'bench.world'
    loaded = LaunchConfiguration('loaded').perform(context) == 'true'
    closeup = LaunchConfiguration('closeup').perform(context) == 'true'
    scene.write_text(world(hil and not native, Path(temp.name), part, use_mesh, loaded, closeup,
                           count, belt_camera=belt, route_fixture=route_fixture, route_feed=route_feed,
                           random_entry=spawn_seed >= 0))
    path = Path(temp.name) / 'so101.urdf'
    path.write_text(robot(gazebo=True))
    sdf = path.with_suffix(".sdf")
    sdf.write_text(gazebo_arm(path))
    wait = str(timeout('pick_place_action'))
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: temp.cleanup())])),
        ExecuteProcess(cmd=['gzserver', '-s', 'libgazebo_ros_init.so', '-s',
                            'libgazebo_ros_factory.so', str(scene)], output='screen',
                       additional_env={'GAZEBO_MODEL_DATABASE_URI': ''},
                       on_exit=Shutdown(reason='Gazebo stopped')),
        frames(),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', 'so101', '-file', str(sdf), '-timeout', wait]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', 'joint_trajectory_controller',
                        '-c', '/so101/controller_manager', '--controller-manager-timeout', wait,
                        '--service-call-timeout', wait]),
        cell,
    ]
    if route_feed:
        actions.insert(0, LogInfo(msg=f'Mixed conveyor spawn_seed={spawn_seed} (replay with spawn_seed:={spawn_seed})'))
    if gui:
        actions.append(ExecuteProcess(cmd=['gzclient'], additional_env={'GAZEBO_MODEL_DATABASE_URI': ''},
                                      on_exit=Shutdown(reason='GUI closed')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tf_only', default_value='false', choices=['true', 'false'],
                              description='Publish SO-101 and camera TF without launching the local bench.'),
        DeclareLaunchArgument('publish_table_tf', default_value='auto', choices=['auto', 'true', 'false'],
                              description='Auto publishes world to worktable only for the standalone bench.'),
        DeclareLaunchArgument('route_fixture', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('route_feed', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('spawn_seed', default_value='auto',
                              description='Mixed feed: auto draws once per run, >=0 replays, -1 fixes the centre.'),
        DeclareLaunchArgument('trial_picks', default_value='0', choices=['0', '1', '6']),
        DeclareLaunchArgument('mode', default_value=CFG['system']['mode'], choices=['sim', 'mock']),
        DeclareLaunchArgument('tray', default_value='team', choices=['team', 'reference', 'suction'],
                              description='Open team mesh or reference boxes. Handover is virtual.'),
        DeclareLaunchArgument('loaded', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('belt_camera', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('closeup', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('part', default_value='608ZZ', choices=list(BENCH['bearings'])),
        DeclareLaunchArgument('native_inspection', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('hil', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
