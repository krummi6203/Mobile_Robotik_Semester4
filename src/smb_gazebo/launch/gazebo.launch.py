from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    
    # Pfade als Substitution-Objekte
    smb_gazebo_path = FindPackageShare("smb_gazebo")
    smb_description_path = FindPackageShare("smb_description")
    ros_gz_sim_path = FindPackageShare("ros_gz_sim")
    ros_gz_bridge_path = FindPackageShare("ros_gz_bridge")

    world_file_path = PathJoinSubstitution([
        smb_gazebo_path,
        "worlds",
        LaunchConfiguration("world_file"),
    ])
    
    declared_arguments = [
        DeclareLaunchArgument("world_file", default_value="warehouse.world"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.25"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("paused", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("debug", default_value="false"),
        DeclareLaunchArgument("verbose", default_value="false"),
        DeclareLaunchArgument("run_gui", default_value="true"),
    ]

    # SMB Roboter Modell laden
    load_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([smb_description_path, "launch", "load.launch.py"])
        )
    )
    
    # Gazebo Simulation starten (Jazzy Fix für gz_args)
    gz_args_value = PythonExpression([
        "'-r ' if '", LaunchConfiguration("paused"), "' == 'false' else ''",
        " + ",
        "'-v4 ' if '", LaunchConfiguration("verbose"), "' == 'true' else ''",
        " + ",
        "'", world_file_path, "'"
    ])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([ros_gz_sim_path, "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={
            "gz_args": gz_args_value,
            "on_exit_shutdown": "true",
        }.items(),
    )

    # Roboter in die Welt setzen
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", "smb",
            "-x", LaunchConfiguration("x"),
            "-y", LaunchConfiguration("y"),
            "-z", LaunchConfiguration("z"),
            "-Y", LaunchConfiguration("yaw"),
        ],
        output="screen",
    )

    # Bridge zwischen ROS und Gazebo
    ros_gz_bridge_config = PathJoinSubstitution([
        smb_gazebo_path, "config", "smb_gz_bridge.yaml"
    ])

    ros_gz_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([ros_gz_bridge_path, "launch", "ros_gz_bridge.launch.py"])
        ),
        launch_arguments={
            "bridge_name": "ros_gz_bridge",
            "config_file": ros_gz_bridge_config,
        }.items(),
    )

    return LaunchDescription(
        declared_arguments
        + [
            load_launch,
            gz_sim,
            spawn_robot,
            ros_gz_bridge,
        ]
    )