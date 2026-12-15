"""M2: one intruder through the north breach, fence sensor, lidar detector,
Kalman tracker, IFF, and the UGVs (LUP-2 by default, east sector) leaving
their patrol to investigate the alert and follow the track. The base is
fully robotic: the UGV that captures the intruder escorts him to the
detention building.

With soldiers:=true three more soldiers walk around the base, on top of the
quick reaction soldiers at their posts: they all carry transponders
(recognised as FRIEND), radio spot reports when they see the intruder, and
escort a captured intruder to the detention building instead of the UGV.

P1 mission (engagement:=contain, default): the UGVs never capture. The
engaged UGV blocks the intruder in front of him, warns him by loudspeaker and
keeps contact; the closest free quick reaction soldier (qrf:=true, default,
five posts around the base) comes,
and after the operator confirms the hand-over (dashboard ACK, or
"HANDOVER <id>" on /c2/ack) escorts him to the detention building. The
intruder's reaction to the warnings is on_warning:=stop|evade|ignore. The
radio between the C2 and the UGVs is simulated (radio:=true, default): jam a
robot with
  ros2 topic pub --once /sim/radio_jam std_msgs/String "{data: 'lup1'}"
and it goes to its safe state. engagement:=capture gives the earlier
behaviour (the UGV captures and escorts).

perception:=emulated (P2 measured step) leaves the intruder actor, the fence
sensor and the lidar person detector out: an external node publishes the
person detections on /perimeter/detections (an emulated detection of a
scripted intruder). Tracking, IFF and allocation run unchanged.

With discovery_server:=true a Fast DDS discovery server is started first and
every process of the launch uses it. Needed on machines where the default
multicast discovery does not find all the ~50 processes of three robots
(seen on WSL2: some nodes never discover each other, robots never localize).
"""

import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from perimeter_defense_world.geometry import load_layout


def _launch(context, *args, **kwargs):
    g = lambda n: LaunchConfiguration(n).perform(context)   # noqa: E731
    bringup = get_package_share_directory('perimeter_defense_bringup')
    launch_dir = os.path.join(bringup, 'launch')
    viz_params = os.path.join(get_package_share_directory('perimeter_defense_viz'),
                              'config', 'viz.yaml')

    def include(name, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments=args.items())

    robots = [r for r in g('robots').split(',') if r]
    # A single UGV patrols the whole base; several UGVs keep their sectors.
    patrol_route = 'base' if len(robots) == 1 else ''
    contain = g('engagement') == 'contain'
    radio = g('radio').lower() == 'true'
    if g('soldiers').lower() == 'true':
        soldiers = list(load_layout().soldiers)
    elif g('qrf').lower() == 'true':
        # Only the quick reaction soldiers, at their posts. The ones on patrol walk the
        # whole base, and with perception:=emulated they are not detected at all, so their
        # transponder fixes have no track of their own to bind to and spend the day next to
        # the tracks of other people. A soldier at his post only leaves it when he is sent.
        soldiers = [s for s in load_layout().soldiers if s.startswith('qrf')]
    else:
        soldiers = []
    callsigns = [load_layout().soldiers[s].callsign for s in soldiers]
    emulated = g('perception') == 'emulated'
    intruders = [] if emulated else ['intruder1']
    # With perception:=emulated the intruders are not Gazebo actors, but a soldier still has
    # to find the one he is sent to: the emulator publishes its people under these names on
    # /sim/actors/<name>/pose and /sim/actors/<name>/state, the topics the soldier reads.
    emulated_names = [n for n in g('emulated_intruders').split(',') if n]
    actors = ','.join([f'{i}:north_breach' for i in intruders] + [f'{s}:soldier' for s in soldiers])
    # The reinforcement team that comes from outside: three soldiers on foot and three
    # vehicles, all of them real bodies in the world (see reinforcement.launch.py).
    reinforcement = g('reinforcement').lower() == 'true'
    team = ['int1', 'int2', 'int3'] if reinforcement else []
    if team:
        actors = ','.join([a for a in [actors] if a] + [f'{s}:reinforcement' for s in team])
    vehicles = 'duba:van,crc1:scout,crc2:scout' if reinforcement else ''
    # Transport UGVs take captured persons over (not with soldiers, who escort them).
    transports = [] if soldiers else [t for t in g('transports').split(',') if t and t != 'none']
    fleet = robots + transports

    actions = [
        # Gazebo transport on loopback (see world.launch.py), for every process of the launch.
        SetEnvironmentVariable('GZ_IP', os.environ.get('GZ_IP', '127.0.0.1')),
        include('world.launch.py', {'world_variant': g('world_variant'), 'headless': g('headless'),
                                    'headless_rendering': g('headless_rendering'),
                                    'quality': g('quality'), 'actors': actors,
                                    'vehicles': vehicles}),
        TimerAction(period=3.0, actions=[
            *[include('robot.launch.py', {'robot': r, 'enable_camera': g('enable_camera'),
                                          'patrol_route': patrol_route, 'lidar_rate': g('lidar_rate'),
                                          'radio': 'true' if radio else 'false'})
              for r in robots],
            *[include('robot.launch.py', {'robot': t, 'enable_camera': 'false', 'start_patrol': 'false',
                                          'variant': 'transport', 'lidar_rate': g('lidar_rate')})
              for t in transports],
            *[include('intruder.launch.py', {'name': i, 'spawn': 'north_breach',
                                             'route': g('route'), 'start_delay': g('start_delay'),
                                             'robots': ','.join(fleet), 'engagement': g('engagement'),
                                             'on_warning': g('on_warning')})
              for i in intruders],
        ]),
        include('defense.launch.py', {'robots': ','.join(robots), 'transports': ','.join(transports),
                                      'mode': g('mode'),
                                      'escort_by': 'soldier' if soldiers else 'robot',
                                      'engagement': g('engagement'),
                                      'handover_confirm': g('handover_confirm'),
                                      'perception': g('perception')}),
        Node(package='perimeter_defense_viz', executable='layout_markers', name='layout_markers',
             parameters=[viz_params, {'aerial_variant': g('world_variant'),
                                      'routes': patrol_route or ','.join(robots)}]),
        Node(package='perimeter_defense_viz', executable='fleet_markers', name='fleet_markers',
             parameters=[viz_params, {'use_sim_time': True, 'robots': fleet,
                                      'callsigns': [callsign(r) for r in fleet]}]),
        Node(package='perimeter_defense_viz', executable='status_board', name='status_board',
             parameters=[viz_params, {'use_sim_time': True, 'soldiers': ','.join(callsigns),
                                      'robots': fleet, 'callsigns': [callsign(r) for r in fleet]}]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(bringup, 'rviz', 'fob3.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(g('rviz'))),
    ]
    if intruders or soldiers:
        # Exercise truth overlay (where the actors really are), for the operator only.
        # With perception:=emulated the emulator draws its scripted intruder there itself.
        actions.append(Node(package='perimeter_defense_sim', executable='truth_markers', name='truth_markers',
                            parameters=[{'use_sim_time': True, 'actors': intruders or [''],
                                         'friendly_actors': soldiers or [''],
                                         'friendly_labels': callsigns or ['']}]))
    if radio:
        actions.append(Node(package='perimeter_defense_sim', executable='radio_channel', name='radio_channel',
                            parameters=[{'use_sim_time': True, 'robots': robots}], output='screen'))
    if reinforcement:
        # The team that comes from outside the base once an intruder is confirmed inside it.
        # Off by default: it changes nothing the exercise measures, so turn it on to see it.
        actions.append(TimerAction(period=4.0, actions=[
            include('reinforcement.launch.py', {'team': ','.join(team)})]))
    if not contain:
        actions.append(LogInfo(msg='engagement:=capture: the UGVs capture and escort (earlier behaviour)'))
    if g('dashboard').lower() == 'true':
        dashboard_args = {'robots': ','.join(fleet), 'routes': patrol_route or ','.join(robots)}
        actions.append(include('dashboard.launch.py', dashboard_args))
    if soldiers:
        actions.append(TimerAction(period=3.0, actions=[
            include('soldiers.launch.py', {
                'soldiers': ','.join(soldiers),
                'intruders': ','.join(intruders or emulated_names) or 'intruder1'})]))
    if g('discovery_server').lower() == 'true':
        port = g('discovery_port')
        # The server binary itself: the 'fastdds discovery' wrapper does not pass Ctrl+C on,
        # and the orphaned server kept the port busy for the next run.
        exe = shutil.which('fast-discovery-server') or 'fastdds'
        cmd = [exe] if exe != 'fastdds' else [exe, 'discovery']
        server = ExecuteProcess(cmd=cmd + ['-i', '0', '-l', '127.0.0.1', '-p', port],
                                name='discovery_server', output='screen')
        # Without the server no node finds any other: stop at once with the reason.
        msg = (f'ERROR: the discovery server stopped (UDP port {port} already in use by another '
               'discovery server?). Run: pkill -9 -f fast-discovery; pkill -9 -f fastdds; pkill -9 -f "gz sim" '
               'and start again, or choose another port with discovery_port:=11888')

        def on_exit(event, _context):
            # A failure exits with an error code; a normal Ctrl+C does not.
            if event.returncode and event.returncode > 0:
                return [LogInfo(msg=msg), Shutdown(reason='discovery server stopped')]
            return None

        stop = RegisterEventHandler(OnProcessExit(target_action=server, on_exit=on_exit))
        return [SetEnvironmentVariable('ROS_DISCOVERY_SERVER', f'127.0.0.1:{port}'),
                server, stop, TimerAction(period=1.0, actions=actions)]
    return actions


def callsign(robot: str) -> str:
    """lup2 -> LUP-2, trn1 -> TRN-1"""
    head = robot.rstrip('0123456789')
    return f'{head.upper()}-{robot[len(head):]}' if head != robot else robot.upper()


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('world_variant', default_value='day'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('lidar_rate', default_value='',
                              description="robot lidar scans per second ('' = 10); 5 halves the rendering load"),
        DeclareLaunchArgument('headless_rendering', default_value='true',
                              description='false: sensors rendered through the display (GPU on WSL2)'),
        DeclareLaunchArgument('quality', default_value='high', description='high or low'),
        DeclareLaunchArgument('enable_camera', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('route', default_value='west', description='west or east'),
        DeclareLaunchArgument('robots', default_value='lup2',
                              description='comma separated, e.g. lup1,lup2,lup3'),
        DeclareLaunchArgument('transports', default_value='none',
                              description='transport UGVs escorting captured persons, capture mode only '
                                          '(e.g. trn1; none = the interceptor escorts them itself)'),
        DeclareLaunchArgument('engagement', default_value='contain',
                              description='contain (P1: block, warn, keep contact, hand over to a soldier) '
                                          'or capture (earlier behaviour)'),
        DeclareLaunchArgument('emulated_intruders', default_value='',
                              description='with perception:=emulated, the names of the intruders the '
                                          'external emulator publishes, so the soldiers can see them '
                                          '(e.g. I1,I2,I3)'),
        DeclareLaunchArgument('qrf', default_value='true',
                              description='quick reaction soldiers at their posts around the base'),
        DeclareLaunchArgument('on_warning', default_value='stop',
                              description='intruder reaction to a UGV warning: stop, evade or ignore'),
        DeclareLaunchArgument('handover_confirm', default_value='operator',
                              description='operator (dashboard ACK or /c2/ack) or auto'),
        DeclareLaunchArgument('reinforcement', default_value='false',
                              description='the reinforcement team from outside the base: siren, '
                                          'van, soldiers and two scouting robots'),
        DeclareLaunchArgument('radio', default_value='true',
                              description='simulated radio C2 <-> UGVs (jamming on /sim/radio_jam, '
                                          'safe state on board)'),
        DeclareLaunchArgument('soldiers', default_value='false',
                              description='own soldiers on foot (spot reports, escort); '
                                          'default: fully robotic base'),
        DeclareLaunchArgument('mode', default_value='predictive',
                              description='predictive (interception point) or naive (last position); '
                                          'switch at runtime from the dashboard or with ros2 param set'),
        DeclareLaunchArgument('dashboard', default_value='true',
                              description='C2 web dashboard on http://localhost:2525'),
        DeclareLaunchArgument('start_delay', default_value='15.0',
                              description='s before the intruder starts walking'),
        DeclareLaunchArgument('perception', default_value='lidar',
                              description='lidar (fence sensor + lidar person detector, intruder actor) or '
                                          'emulated (no intruder actor; detections from an external node)'),
        DeclareLaunchArgument('discovery_server', default_value='false',
                              description='start a Fast DDS discovery server and use it (WSL2, many robots)'),
        DeclareLaunchArgument('discovery_port', default_value='11811'),
        OpaqueFunction(function=_launch),
    ])
