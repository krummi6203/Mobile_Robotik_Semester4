from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # Pfad zur URDF Datei
    description_file = PathJoinSubstitution(
        [FindPackageShare("smb_description"), "urdf", "smb.urdf.xacro"]
    )

    # Jazzy Fix: Command direkt als String-Substitution verwenden
    robot_description_content = Command(['xacro ', description_file])

    robot_description = ParameterValue(
        robot_description_content,
        value_type=str
    )

    # Robot State Publisher node
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description, 
            "use_sim_time": True
        }],    
    )

    return LaunchDescription([
        robot_state_publisher_node,
    ])