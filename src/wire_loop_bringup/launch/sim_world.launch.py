import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory("wire_loop_bringup")
    xacro_path = os.path.join(pkg_share, "urdf", "mobile_iiwa.urdf.xacro")
    default_world = os.path.join(pkg_share, "worlds", "wire_loop_world.sdf")

    world_arg = DeclareLaunchArgument("world", default_value=default_world)
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="true")
    spawn_x_arg = DeclareLaunchArgument("spawn_x", default_value="-1.5")
    spawn_y_arg = DeclareLaunchArgument("spawn_y", default_value="0.0")
    headless_arg = DeclareLaunchArgument("headless", default_value="false")

    robot_description = ParameterValue(
        Command(["xacro ", xacro_path]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    from launch.substitutions import PythonExpression
    gz_args_expr = PythonExpression([
        "'-r -s -v 2 ' if '", LaunchConfiguration("headless"), "' == 'true' else '-r -v 4 '"
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={
            "gz_args": [gz_args_expr, LaunchConfiguration("world")],
            "on_exit_shutdown": "true",
        }.items(),
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "/robot_description",
            "-name", "mobile_iiwa",
            "-x", LaunchConfiguration("spawn_x"),
            "-y", LaunchConfiguration("spawn_y"),
            "-z", "0.005",
        ],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/model/mobile_iiwa/odom_fused@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/fra2mo/camera@sensor_msgs/msg/Image[gz.msgs.Image",
            "/fra2mo/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/wrist_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/wrist_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/wrist_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/world/wire_loop_world/model/mobile_iiwa/link/link_7/sensor/ring_contact_sensor/contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
        ],
        remappings=[
            ("/fra2mo/camera", "/fra2mo/camera/image_raw"),
            ("/fra2mo/camera_info", "/fra2mo/camera/camera_info"),
            ("/wrist_camera/image", "/wrist_camera/image_raw"),
            ("/model/mobile_iiwa/odom_fused", "/odom"),
            ("/world/wire_loop_world/model/mobile_iiwa/link/link_7/sensor/ring_contact_sensor/contact", "/ring/contact"),
        ],
        output="screen",
    )

    odom_tf_node = Node(
        package="wire_loop_bringup",
        executable="odom_tf_broadcaster.py",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    effort_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["effort_controller", "--controller-manager", "/controller_manager"],
    )

    load_jsb = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot, on_exit=[jsb_spawner])
    )
    load_effort = RegisterEventHandler(
        OnProcessExit(target_action=jsb_spawner, on_exit=[effort_spawner])
    )

    return LaunchDescription([
        world_arg,
        use_sim_time_arg,
        spawn_x_arg,
        spawn_y_arg,
        headless_arg,
        robot_state_publisher,
        gazebo,
        spawn_robot,
        bridge,
        odom_tf_node,
        load_jsb,
        load_effort,
    ])
