"""Stage A/B Gazebo bringup: world, robot, GT odom, TF; Nav2 added later."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("go2_llm_nav")
    gzshare = get_package_share_directory("gazebo_ros")
    nav2share = get_package_share_directory("nav2_bringup")
    urdf = os.path.join(share, "urdf", "probe_planar.urdf")
    with open(urdf) as f:
        robot_desc = f.read()

    world = LaunchConfiguration("world")
    model_name = LaunchConfiguration("model_name")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    gazebo_verbose = LaunchConfiguration("gazebo_verbose")
    use_nav2 = LaunchConfiguration("use_nav2")
    map_yaml = LaunchConfiguration("map_yaml")
    nav2_params = LaunchConfiguration("nav2_params")
    graph_json = LaunchConfiguration("graph_json")
    occupancy_pgm = LaunchConfiguration("occupancy_pgm")
    occupancy_yaml = LaunchConfiguration("occupancy_yaml")
    instruction = LaunchConfiguration("instruction")
    use_goal_hint = LaunchConfiguration("use_goal_hint")
    run_dir = LaunchConfiguration("run_dir")
    goal_json = LaunchConfiguration("goal_json")
    max_decisions = LaunchConfiguration("max_decisions")
    max_api_calls = LaunchConfiguration("max_api_calls")

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gzshare, "launch", "gzserver.launch.py")
        ),
        launch_arguments={
            "world": world,
            "verbose": gazebo_verbose,
        }.items(),
    )

    spawn = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                arguments=[
                    "-entity", model_name,
                    "-file", urdf,
                    "-x", spawn_x,
                    "-y", spawn_y,
                    "-z", spawn_z,
                    "-Y", spawn_yaw,
                ],
                output="screen",
            )
        ],
    )

    # Publish /map directly from the offline PGM/YAML: nav2_map_server's
    # lifecycle activation is unreliable here, which left the global costmap
    # with no map (all free) and made it plan through walls.
    map_server = Node(
        package="go2_llm_nav",
        executable="static_map_publisher",
        parameters=[{"map_yaml": map_yaml, "use_sim_time": True}],
        condition=IfCondition(use_nav2),
        output="screen",
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2share, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "autostart": "true",
            "params_file": nav2_params,
            "use_composition": "False",
        }.items(),
        condition=IfCondition(use_nav2),
    )
    nav2_start = TimerAction(period=6.0, actions=[navigation])

    planner = Node(
        package="go2_llm_nav",
        executable="planner_node",
        parameters=[
            {
                "graph_json": graph_json,
                "occupancy_pgm": occupancy_pgm,
                "occupancy_yaml": occupancy_yaml,
                "instruction": instruction,
                "goal_json": goal_json,
                "use_goal_hint": use_goal_hint,
                "run_dir": run_dir,
                "max_decisions": max_decisions,
                "max_api_calls": max_api_calls,
                "use_sim_time": True,
            }
        ],
        condition=IfCondition(use_nav2),
        output="screen",
    )
    instruction_node = Node(
        package="go2_llm_nav",
        executable="instruction_node",
        parameters=[{"instruction": instruction, "use_sim_time": True}],
        condition=IfCondition(use_nav2),
        output="screen",
    )
    status_node = Node(
        package="go2_llm_nav",
        executable="status_node",
        parameters=[
            {
                "run_dir": run_dir,
                "goal_json": goal_json,
                "use_sim_time": True,
            }
        ],
        condition=IfCondition(use_nav2),
        output="screen",
    )
    safety = Node(
        package="go2_llm_nav",
        executable="safety_guard",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_nav2),
        output="screen",
    )
    nav_nodes_start = TimerAction(
        period=9.0, actions=[planner, instruction_node, status_node, safety]
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable(
                "GAZEBO_MODEL_PATH",
                os.path.expanduser("~/workspace/matterport3D2world/out/models"),
            ),
            # Fast DDS shared-memory ports leak across killed launches on this
            # host; force UDP-only for every node launched here so TF topics
            # and lifecycle services are not lost.
            SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
            SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
            SetEnvironmentVariable(
                "NAVCORE_ROOT",
                os.path.expanduser("~/workspace/matterport3D2world"),
            ),
            DeclareLaunchArgument(
                "world",
                default_value=os.path.join(
                    share, "worlds", "mp3d_8194nk5LbLH.world"
                ),
            ),
            DeclareLaunchArgument("model_name", default_value="probe"),
            DeclareLaunchArgument("spawn_x", default_value="2.8024"),
            DeclareLaunchArgument("spawn_y", default_value="-3.7820"),
            DeclareLaunchArgument("spawn_z", default_value="0.0986"),
            DeclareLaunchArgument("spawn_yaw", default_value="1.3484"),
            DeclareLaunchArgument("robot", default_value="probe"),
            DeclareLaunchArgument("use_nav2", default_value="false"),
            DeclareLaunchArgument(
                "map_yaml",
                default_value=os.path.join(share, "maps", "occupancy.yaml"),
            ),
            DeclareLaunchArgument(
                "nav2_params",
                default_value=os.path.join(
                    share, "config", "nav2_params.yaml"
                ),
            ),
            DeclareLaunchArgument("gazebo_verbose", default_value="false"),
            DeclareLaunchArgument(
                "graph_json",
                default_value=os.path.expanduser(
                    "~/workspace/matterport3D2world/out/experiments/"
                    "global_node_deepseek_stage0/global_nodes.json"
                ),
            ),
            DeclareLaunchArgument(
                "occupancy_pgm",
                default_value=os.path.expanduser(
                    "~/workspace/matterport3D2world/out/experiments/"
                    "global_node_deepseek_stage0/maps/occupancy.pgm"
                ),
            ),
            DeclareLaunchArgument(
                "occupancy_yaml",
                default_value=os.path.expanduser(
                    "~/workspace/matterport3D2world/out/experiments/"
                    "global_node_deepseek_stage0/maps/occupancy.yaml"
                ),
            ),
            DeclareLaunchArgument("instruction", default_value=""),
            DeclareLaunchArgument(
                "run_dir", default_value="/tmp/go2_llm_nav_run"
            ),
            DeclareLaunchArgument("goal_json", default_value=""),
            DeclareLaunchArgument("max_decisions", default_value="40"),
            DeclareLaunchArgument("max_api_calls", default_value="60"),
            gzserver,
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    {"robot_description": robot_desc, "use_sim_time": True}
                ],
                output="screen",
            ),
            Node(
                package="go2_llm_nav",
                executable="tf_map_odom",
                # /tf_static (transient local) was not delivered under the
                # current Fast DDS setup; broadcast the identity map->odom on
                # the normal volatile /tf instead.
                parameters=[{"use_sim_time": True}],
                output="screen",
            ),
            spawn,
            map_server,
            nav2_start,
            nav_nodes_start,
        ]
    )
