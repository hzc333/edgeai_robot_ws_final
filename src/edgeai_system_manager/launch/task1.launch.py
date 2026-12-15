# Copyright 2026 EdgeAI Robotics Challenge Team
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Task 1 entry point with stable run identity and optional simulation.

With simulation:=false the system runs on real machines: side:=edge on the edge node and
side:=robots robot:=robot_N on each robot, all with the same run_id. A robot's side is
its hardware (real_robot.launch.py), its stack with the real-robot Nav2 profile and, for
the Task 1 robots, target detection; robot_1 also runs SLAM (slam_runner).

explorers:=2 (scenario:=midterm rescue:=frozen) lets robot_2 explore too, with its own
SLAM in the arena frame from midterm_robot_2: map_manager merges its map into robot_1's,
each robot has an exploration coordinator, and both hand SLAM over to AMCL at the freeze.
"""

import json
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from edgeai_common.config import DEVELOPMENT_ARENA_ENV, find_config_dir, resolve_parameters
from edgeai_system_manager.bootstrap import initialize_artifacts
from edgeai_system_manager.storage import atomic_bytes, new_run_id, RunStore
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.actions import EmitEvent, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Camera mount arguments passed on to real_robot.launch.py when given.
CAMERA_MOUNT = ('camera_x', 'camera_y', 'camera_z', 'camera_pitch')
REAL_GATE_TIMEOUT_S = 600.0
# Lower the run mode's motion limits on the robots (robot_stack.launch.py).
SPEED_CAPS = ('max_linear_cap_mps', 'max_angular_cap_radps')


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    config = find_config_dir(value('config_dir'))
    # arena_file:= a real test arena's values (config/arenas/*.yaml: markers, start poses)
    # for every node of this launch; each machine of a run must name the same file.
    arena = []
    if value('arena_file'):
        path = Path(value('arena_file')).expanduser()
        path = path if path.is_absolute() or path.is_file() else config / path
        if not path.is_file():
            raise ValueError(f'arena_file {value("arena_file")!r} not found')
        os.environ[DEVELOPMENT_ARENA_ENV] = str(path.resolve())
        arena = [SetEnvironmentVariable(DEVELOPMENT_ARENA_ENV, str(path.resolve()))]
    runs = Path(value('runs_root')).expanduser().resolve()
    runs.mkdir(parents=True, exist_ok=True)
    active = runs / 'active_run.txt'
    run_id = value('run_id')
    if not run_id:
        run_id = active.read_text().strip() if active.exists() else new_run_id()
    if run_id == 'new':
        run_id = new_run_id()
    mode = value('run_mode')
    robots = value('robots').split(',')
    # side:= edge | robots splits the deployment across machines (robots with the
    # simulation, the edge node); both need the same explicit run_id.
    side = value('side')
    if side not in ('all', 'edge', 'robots'):
        raise ValueError("side must be 'all', 'edge' or 'robots'")
    if side != 'all' and not value('run_id').startswith('run-'):
        raise ValueError('side:=edge|robots needs an explicit run_id:=run-...')
    sim = value('simulation').lower() == 'true'
    # robot_profile:=real runs the real robots' navigation and exploration values in the
    # simulation too (to check them on a final-size arena); auto: real only on robots.
    profile = value('robot_profile').lower()
    if profile not in ('auto', 'sim', 'real'):
        raise ValueError("robot_profile must be 'auto', 'sim' or 'real'")
    real_profile = profile == 'real' or (profile == 'auto' and not sim)
    # Real robots each run their own side: robot:= names the robot of this machine.
    robot = value('robot')
    if not sim and side == 'all':
        raise ValueError('simulation:=false runs side:=edge on the edge node and '
                         'side:=robots robot:=robot_N on each robot')
    if bool(robot) != (not sim and side == 'robots'):
        raise ValueError('robot:= is for side:=robots with simulation:=false, and needed there')
    # scenario:=midterm (midterm check arena): robot_2 parked in the start area, the SLAM
    # map in the arena frame, target detection and fusion and the rescue coordinator;
    # with rescue:=midterm robot_1 drives back to its start pose once exploration ends.
    # parked_robots (robot_3/robot_4): start in the arena like robot_2 and stay parked at
    # start_robot_N during Task 1 (at most two robots map and detect); system_manager
    # relocalizes them there for Task 2A.
    midterm = value('scenario') == 'midterm'
    if value('world') and not midterm:
        raise ValueError('world:= needs scenario:=midterm (its frame and start area)')
    parked = [r for r in value('parked_robots').split(',') if r]
    if parked and not midterm:
        raise ValueError('parked_robots needs scenario:=midterm')
    # 'true' is the earlier spelling of 'midterm'.
    rescue = {'true': 'midterm'}.get(value('rescue').lower(), value('rescue').lower())
    if rescue not in ('midterm', 'frozen', 'false'):
        raise ValueError("rescue must be 'midterm', 'frozen' or 'false'")
    if not set(parked) <= {'robot_3', 'robot_4'} or len(set(parked)) != len(parked):
        raise ValueError('parked_robots must be robot_3 and/or robot_4, without duplicates')
    if value('explorers') not in ('1', '2'):
        raise ValueError('explorers must be 1 or 2')
    explorers = ['robot_1', 'robot_2'][:int(value('explorers'))]
    if len(explorers) == 2 and not (midterm and rescue == 'frozen'):
        raise ValueError('explorers:=2 needs scenario:=midterm rescue:=frozen')
    task1_robots = ['robot_1', 'robot_2']
    if midterm:
        robots = task1_robots + parked
        if value('mock_targets').lower() == 'true':
            raise ValueError('scenario:=midterm uses target fusion, not mock_targets')
    if not robots or robots[0] != 'robot_1' or len(set(robots)) != len(robots):
        raise ValueError('robots must start with robot_1 and contain no duplicates')
    if robot and robot not in robots:
        raise ValueError(f'robot:={robot} is not one of the robots {robots}')
    # The robots this launch starts the robot side of.
    local = [robot] if robot else robots
    if side == 'robots':
        # The run store belongs to the edge node; a robot only reads whether a map exists.
        snapshot = runs / run_id / 'system/map_snapshot.json'
        frozen_map = snapshot.exists() and json.loads(snapshot.read_text()).get('frozen', False)
    else:
        store = RunStore(runs, run_id, {'run_mode': mode, 'robots': robots})
        try:
            initialize_artifacts(store, config, mode, robots)
            frozen_map = (store.read('system/map_snapshot.json') or {}).get('frozen', False)
            atomic_bytes(active, (run_id + '\n').encode())
        finally:
            store.close()
    shared = {'use_sim_time': sim, 'config_dir': str(config), 'run_mode': mode}
    exploration = Path(get_package_share_directory('edgeai_exploration'))
    manager = {'run_id': run_id, 'runs_root': str(runs), 'robot_ids': robots,
               'task2b_start_pose_ids': value('task2b_start_pose_ids')}
    # SLAM Toolbox maps lie half a cell off and can drop their far edge; map_manager
    # corrects both (center_karto_cells, complete_max_edges with robot_1's scans). robot_1
    # maps alone (ADR-0001) unless explorers:=2 adds robot_2's own SLAM.
    mapping = {'use_sim_time': sim, 'config_dir': str(config),
               'run_directory': str(runs / run_id),
               'slam_params': str(exploration / 'config/slam.yaml'),
               'center_slam_cells': True, 'edge_scan_topic': '/robot_1/scan'}
    explorer = {}
    robot_side = []
    if side != 'all':
        # SLAM's map -> robot_1/odom is in robot_1's control loop: on separate machines it
        # runs on robot_1, started and stopped by map_manager on the edge (ADR-0004).
        mapping['slam_runner'] = '/robot_1/slam_runner'
    if midterm:
        manager['start_pose_ids'] = ','.join(
            (['robot_2:midterm_robot_2'] if 'robot_2' not in explorers else [])
            + [f'{r}:start_{r}' for r in parked])
        manager['slam_robot_ids'] = ','.join(explorers)
        mapping['odom_frame'] = 'robot_1/arena_odom'
        # Two explorers are both cleared from the live map (map_manager.merge), the
        # others only at the freeze.
        mapping['clear_robot_ids'] = ','.join(
            (['robot_1'] if len(explorers) == 2 else []) + ['robot_2'] + parked)
        if 'robot_2' in explorers:
            mapping['extra_slam_robots'] = 'robot_2:robot_2/arena_odom'
            explorer['partner_robot_ids'] = 'robot_2'

        # The final rules end exploration where robot_1 stands. It still drives back for
        # the midterm Part 2 (both robots start in the start area).
        if rescue == 'midterm':
            explorer = {'return_pose_id': 'midterm_robot_1'}
    if real_profile:
        # Real robots (2026-12-12 test): the first maps come from one sparse RPLIDAR scan,
        # so the simulation's 0.30 m wall clearance and goal margins left no reachable
        # frontier at the start. At the organizers' 0.15 m/s and slow in-place turns a goal
        # across mapped floor takes 25-37 s, which the 20 s no-growth limit ended early.
        # Their level camera, 0.105 m up, sees all of a 0.35 m high marker only from about
        # 0.82 m (vertical field of view +-21.6 deg): closer views do not count as seen.
        explorer.update(clearance_m=0.22, unknown_clearance_m=0.10,
                        fallback_goal_margin_m=0.10, no_progress_timeout_s=60.0,
                        goal_timeout_s=35.0,
                        coverage_min_range_m=0.85,
                        coverage_max_views=3,
                        coverage_rounds=2)
    edge = [
        Node(package='edgeai_system_manager', executable='system_manager', output='screen',
             parameters=[shared, manager]),
        Node(package='edgeai_system_manager', executable='event_logger', output='screen',
             parameters=[{'use_sim_time': sim, 'config_dir': str(config),
                          'run_directory': str(runs / run_id),
                          'record_bag': value('record_bag').lower() == 'true'}]),
        Node(package='edgeai_exploration', executable='map_manager', output='screen',
             parameters=[mapping]),
        Node(package='edgeai_exploration', executable='exploration_coordinator', output='screen',
             parameters=[shared, explorer]),
        *(Node(package='edgeai_exploration', executable='exploration_coordinator',
               name=f'exploration_coordinator_{r}', output='screen',
               parameters=[shared, {**explorer, 'robot_id': r, 'partner_robot_ids': 'robot_1'}])
          for r in explorers[1:]),
    ]
    if side != 'all' and 'robot_1' in local:
        robot_side.append(Node(
            package='edgeai_exploration', executable='slam_runner', name='slam_runner',
            namespace='robot_1', output='screen',
            parameters=[{'use_sim_time': sim, 'slam_params': mapping['slam_params'],
                         'odom_frame': mapping.get('odom_frame', 'robot_1/odom')}]))
    for r in explorers[1:]:
        if side != 'all' and r in local:
            robot_side.append(Node(
                package='edgeai_exploration', executable='slam_runner', name='slam_runner',
                namespace=r, output='screen',
                parameters=[{'use_sim_time': sim, 'slam_params': mapping['slam_params'],
                             'odom_frame': f'{r}/arena_odom', 'robot_id': r}]))
    detecting = [r for r in task1_robots if r in local] if midterm else []
    if midterm:
        perception = {'use_sim_time': sim, 'run_mode': mode, 'config_dir': str(config)}
        # A real robot's detector starts with its hardware, on the RealSense topics.
        if sim:
            robot_side += [Node(package='edgeai_target_perception',
                                executable='target_detector', name='target_detector',
                                namespace=r, output='screen',
                                parameters=[perception, {'robot_id': r, 'use_depth': False}])
                           for r in detecting]
        # The recorder draws on the raw camera images, so it runs with the robots: on the
        # edge node it would pull every image across the network.
        if detecting:
            robot_side.append(
                Node(package='edgeai_target_perception', executable='detection_recorder',
                     name=f'detection_recorder_{robot}' if robot else 'detection_recorder',
                     output='screen',
                     parameters=[{'use_sim_time': sim, 'robot_ids': ','.join(detecting),
                                  'marker_size_m': float(resolve_parameters(mode, config).get(
                                      'aruco.marker_size_m', 0.16)),
                                  'output_dir': str(runs / run_id / 'detections')}],
                     remappings=[] if sim else [
                         (f'/{r}/camera/{topic}', f'/{r}/camera/color/{real}')
                         for r in detecting for topic, real in (
                             ('image', 'image_raw'), ('camera_info', 'camera_info'))]))
        edge.append(
            Node(package='edgeai_target_perception', executable='target_fusion',
                 name='target_fusion', output='screen',
                 parameters=[perception, {'robot_ids': ','.join(task1_robots)}]))
        if rescue == 'midterm':
            # The rescue coordinator waits for TASK2A, rescues S1 and C1, requests FROZEN.
            edge.append(Node(
                package='edgeai_task_coordinator', executable='coordinator',
                name='coordinator', output='screen',
                parameters=[{'use_sim_time': sim, 'config_dir': str(config),
                             'output_dir': str(runs / run_id / 'rescue')}]))
        elif rescue == 'frozen':
            # Task 2A and Task 2B from the frozen Task 1 target list (any targets, all
            # robots); the three nodes load it once finalize_task1 has written it.
            targets = str(runs / run_id / 'task1/targets.json')
            edge += [
                Node(package='edgeai_task_coordinator', executable='coordinator',
                     name='coordinator', output='screen',
                     parameters=[{'use_sim_time': sim, 'config_dir': str(config),
                                  'robot_ids': ','.join(robots), 'frozen_targets': targets,
                                  'platform': 'gazebo' if sim else 'real',
                                  'parameters_file': str(runs / run_id /
                                                         'system/parameters.yaml'),
                                  'output_dir': str(runs / run_id / 'rescue/frozen')}],
                     additional_env={'GZ_PARTITION': 'edgeai-' + run_id} if sim else {}),
                # Stage 3: the interpreter sends rescue updates unless the operator's
                # environment says otherwise (EDGEAI_OUTPUT=mission_plan for the Task 2B path).
                *(Node(package=package, executable=executable, output='screen',
                       parameters=[{'use_sim_time': sim, 'config_dir': str(config),
                                    'frozen_targets': targets}], additional_env=env)
                  for package, executable, env in (
                      ('edgeai_mission_interpreter', 'mission_interpreter',
                       {'EDGEAI_OUTPUT': os.environ.get('EDGEAI_OUTPUT', 'rescue_update')}),
                      ('edgeai_rescue_coordinator', 'mission_validator', {})))]
    if value('mock_targets').lower() == 'true':
        if mode != 'development':
            raise ValueError('mock_targets requires development mode')
        edge.append(Node(package='edgeai_system_manager', executable='mock_empty_targets',
                         output='screen', parameters=[shared]))
    bringup = Path(get_package_share_directory('edgeai_robot_bringup'))
    if sim:
        robot_side.insert(0, SetEnvironmentVariable('GZ_PARTITION', 'edgeai-' + run_id))
        # world:= replaces the midterm arena with another one in the same frame and start
        # area, e.g. a practice arena from tools/generate_practice_arena.py.
        # Only the Task 1 robots run a target detector; the others get no camera sensor.
        world = (('launch/midterm_sim.launch.py', {'part': '1', 'run_mode': mode,
                                                   'world': value('world'),
                                                   'robots': ','.join(robots),
                                                   'cameras': ','.join(task1_robots)})
                 if midterm else ('launch/sim_multi_robot.launch.py',
                                  {'robots': ','.join(robots)}))
        robot_side.insert(1, IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(bringup / world[0])),
            launch_arguments={**world[1], 'stack': 'false',
                              'headless': value('headless'), 'rviz': value('rviz'),
                              'config_dir': str(config)}.items()))
    elif side == 'robots':
        # The robot's hardware: robot_state_publisher and, with hardware:=organizer, the
        # bridge to the shared robot's own stack in its ROS domain (docs/real_robot_deploy.md;
        # robp, none and fake run base_driver instead).
        mount = {name: value(name) for name in CAMERA_MOUNT if value(name)}
        robot_side.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(bringup / 'launch/real_robot.launch.py')),
            launch_arguments={'robot_id': robot, 'hardware': value('hardware'),
                              'detector': str(robot in detecting).lower(),
                              'run_mode': mode, 'config_dir': str(config),
                              **mount}.items()))
    if side != 'edge':
        # midterm: map is the arena frame (robot_1/arena_odom); robot_2 and the parked
        # robots stay visible at their start poses until relocalized for TASK2A.
        # Every key for every robot: launch arguments of an include are global, so an
        # omitted one would inherit the previous robot's value (robot_2 got robot_1's
        # arena_odom and its TF tree broke).
        placement = ({'robot_1': {'odom_origin_pose_id': 'midterm_robot_1',
                                  'parked_start_pose_id': ''},
                      'robot_2': ({'odom_origin_pose_id': 'midterm_robot_2',
                                   'parked_start_pose_id': ''} if 'robot_2' in explorers
                                  else {'odom_origin_pose_id': '',
                                        'parked_start_pose_id': 'midterm_robot_2'}),
                      **{r: {'odom_origin_pose_id': '', 'parked_start_pose_id': f'start_{r}'}
                         for r in parked}}
                     if midterm else {})
        for r in (explorers if midterm else []):
            if r not in local:
                continue
            # SLAM needs <robot>/arena_odom before the stacks (and their identical copy of
            # this static transform) start after the map/TF gate below.
            start = resolve_parameters(mode, config).require(
                'localization.start_poses')[f'midterm_{r}']
            robot_side.append(Node(
                package='tf2_ros', executable='static_transform_publisher',
                name=f'{r}_arena_odom', output='screen', parameters=[{'use_sim_time': sim}],
                arguments=['--x', str(start['x']), '--y', str(start['y']),
                           '--yaw', str(start['yaw']), '--frame-id', f'{r}/arena_odom',
                           '--child-frame-id', f'{r}/odom']))
        # Start only after observed map and TF readiness, independent of machine speed.
        stacks = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/robot_stack.launch.py')),
            launch_arguments={'robot_id': r, 'run_mode': mode,
                              'use_sim_time': str(sim).lower(),
                              'nav_profile': 'real' if real_profile else 'sim',
                              'config_dir': str(config), 'require_competition_state': 'true',
                              **{name: value(name) for name in SPEED_CAPS},
                              'nav_mode': ('slam' if r in explorers and not frozen_map
                                           else 'amcl'),
                              **placement.get(r, {})}.items())
                  for r in local]
        # A real robot may start before the edge node and robot_1's SLAM: it waits longer.
        # The mapping robots' own SLAM transforms: here, the local explorers (another
        # robot waits for robot_1's).
        mapped = [r for r in explorers if r in local] or ['robot_1']
        gate = Node(package='edgeai_exploration', executable='wait_mapping', output='screen',
                    name=f'wait_mapping_{robot}' if robot else 'wait_mapping',
                    parameters=[{'use_sim_time': sim, 'require_tf': not frozen_map,
                                 'tf_robots': ','.join(mapped),
                                 'timeout_s': 90.0 if sim else REAL_GATE_TIMEOUT_S}])

        def mapping_ready(event, context):
            del context
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(reason='map/TF startup gate failed'))]
            return stacks

        robot_side += [RegisterEventHandler(OnProcessExit(target_action=gate,
                                                          on_exit=mapping_ready)), gate]
    return arena + {'all': edge + robot_side, 'edge': edge, 'robots': robot_side}[side]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=''),
        DeclareLaunchArgument('runs_root', default_value='runs'),
        DeclareLaunchArgument('run_id', default_value=''),
        DeclareLaunchArgument('run_mode', default_value='development'),
        DeclareLaunchArgument('robots', default_value='robot_1'),
        DeclareLaunchArgument('simulation', default_value='true'),
        DeclareLaunchArgument('robot_profile', default_value='auto',
                              description="navigation and exploration values: 'sim', "
                                          "'real' (also in the simulation) or 'auto' "
                                          '(real with simulation:=false)'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('record_bag', default_value='true'),
        DeclareLaunchArgument('mock_targets', default_value='false'),
        DeclareLaunchArgument('scenario', default_value='',
                              description="'midterm': midterm arena, two robots, "
                                          'detection and rescue'),
        DeclareLaunchArgument('explorers', default_value='1',
                              description='2: robot_2 explores too, with its own SLAM '
                                          '(scenario:=midterm rescue:=frozen)'),
        DeclareLaunchArgument('parked_robots', default_value='',
                              description='scenario:=midterm: robot_3,robot_4 stay parked at '
                                          'start_robot_N in the arena during Task 1'),
        DeclareLaunchArgument('rescue', default_value='midterm',
                              description="scenario:=midterm: 'midterm' rescues S1/C1 in "
                                          "the midterm arena; 'frozen' runs Task 2A and "
                                          'Task 2B (mission interpreter and validator) on '
                                          "the frozen Task 1 targets; 'false' starts none"),
        DeclareLaunchArgument('task2b_start_pose_ids', default_value='',
                              description="'robot_1:task2b_robot_1,...': robots the organizers "
                                          'move to a predefined Task 2B start pose; the others '
                                          'relocalize where Task 2A left them'),
        DeclareLaunchArgument('side', default_value='all',
                              description='all | edge | robots: everything, only the edge-node '
                                          'processes, or only the robots (with the '
                                          'simulation, or robot:= on a real robot)'),
        DeclareLaunchArgument('robot', default_value='',
                              description='simulation:=false, side:=robots: the robot this '
                                          'machine runs (robot_1 ... robot_4)'),
        DeclareLaunchArgument('hardware', default_value='organizer',
                              description='robot:= only, passed to real_robot.launch.py: '
                                          "organizer (the shared robot's own stack, bridged "
                                          'from its ROS domain), robp, none or fake'),
        *(DeclareLaunchArgument(name, default_value='',
                                description='robot:= only: camera mount for '
                                            'real_robot.launch.py (default: its value)')
          for name in CAMERA_MOUNT),
        DeclareLaunchArgument('arena_file', default_value='',
                              description='Test arena values (markers, start poses) in place '
                                          'of the development ones: a path, or relative to '
                                          'config_dir, e.g. arenas/test_arena.yaml'),
        DeclareLaunchArgument('max_linear_cap_mps', default_value='',
                              description='Robots: lower the linear speed limit to this '
                                          '[m/s] (first motions on real robots)'),
        DeclareLaunchArgument('max_angular_cap_radps', default_value='',
                              description='Robots: lower the angular speed limit to this '
                                          '[rad/s]'),
        DeclareLaunchArgument('world', default_value='',
                              description='scenario:=midterm: SDF world in the midterm arena '
                                          'frame (default: the midterm arena)'),
        OpaqueFunction(function=setup),
    ])
