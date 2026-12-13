import os
import tempfile
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _launch_nav2_with_spawn(context, *args, **kwargs):
    if LaunchConfiguration("use_nav2").perform(context).lower() != "true":
        return []

    pkg_share = get_package_share_directory("wire_loop_bringup")
    nav2_share = get_package_share_directory("nav2_bringup")
    src_params = os.path.join(pkg_share, "config", "nav2_params.yaml")

    spawn_x = float(LaunchConfiguration("spawn_x").perform(context))
    spawn_y = float(LaunchConfiguration("spawn_y").perform(context))

    with open(src_params, "r", encoding="utf-8") as f:
        params = yaml.safe_load(f)

    amcl_pose = params.setdefault("amcl", {}).setdefault("ros__parameters", {}).setdefault("initial_pose", {})
    amcl_pose["x"] = spawn_x
    amcl_pose["y"] = spawn_y

    runtime_params = os.path.join(tempfile.gettempdir(), "wire_loop_nav2_params.yaml")
    with open(runtime_params, "w", encoding="utf-8") as f:
        yaml.safe_dump(params, f, sort_keys=False)

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_share, "launch", "bringup_launch.py")),
            launch_arguments={
                "use_sim_time": "True",
                "map": os.path.join(pkg_share, "maps", "wire_world_map.yaml"),
                "params_file": runtime_params,
            }.items(),
        )
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory("wire_loop_bringup")

    world_arg = DeclareLaunchArgument(
        "world",
        default_value=os.path.join(pkg_share, "worlds", "wire_loop_world.sdf"),
    )
    spawn_x_arg = DeclareLaunchArgument("spawn_x", default_value="-1.5")
    spawn_y_arg = DeclareLaunchArgument("spawn_y", default_value="0.0")
    use_nav2_arg = DeclareLaunchArgument("use_nav2", default_value="true")
    headless_arg = DeclareLaunchArgument("headless", default_value="false")
    use_rviz_arg = DeclareLaunchArgument("use_rviz", default_value="false")

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "sim_world.launch.py")),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "spawn_x": LaunchConfiguration("spawn_x"),
            "spawn_y": LaunchConfiguration("spawn_y"),
            "use_sim_time": "true",
            "headless": LaunchConfiguration("headless"),
        }.items(),
    )

    nav2_launch = OpaqueFunction(function=_launch_nav2_with_spawn)

    iiwa_effort_node = Node(
        package="wire_loop_bringup",
        executable="iiwa_wire_effort_node",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    vision_node = Node(
        package="wire_loop_bringup",
        executable="wire_vision_node.py",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    docking_node = Node(
        package="wire_loop_bringup",
        executable="visual_docking_node.py",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    base_driver_node = Node(
        package="wire_loop_bringup",
        executable="base_wire_driver_node.py",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    orchestrator_node = Node(
        package="wire_loop_bringup",
        executable="mission_orchestrator_node.py",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(pkg_share, "config", "wire_loop.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration("use_rviz"), "' == 'true' and '",
                LaunchConfiguration("headless"), "' != 'true'"
            ])
        ),
        output="screen",
    )

    return LaunchDescription([
        world_arg,
        spawn_x_arg,
        spawn_y_arg,
        use_nav2_arg,
        headless_arg,
        use_rviz_arg,
        sim_launch,
        nav2_launch,
        iiwa_effort_node,
        vision_node,
        docking_node,
        base_driver_node,
        orchestrator_node,
        rviz_node,
    ])
