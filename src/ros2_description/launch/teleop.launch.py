import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None

def generate_launch_description():
    # Pfade zu den Paketen
    description_pkg = get_package_share_directory('ros2_description')
    moveit_config_pkg = get_package_share_directory('kr2_moveit_config')

    # 1. URDF Pfad (Explizit in ros2_description)
    urdf_path = os.path.join(description_pkg, 'urdf', 'kr2_robot_S00V0000M1018.urdf')

    # 2. MoveIt Konfigurationen laden
    # Wir nutzen den Builder, geben aber die URDF von außerhalb an
    moveit_config = (
        MoveItConfigsBuilder("kr2_robot_a1018", package_name="kr2_moveit_config")
        .robot_description(file_path=urdf_path) 
        .robot_description_semantic(file_path="config/kr2_robot_a1018.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .to_moveit_configs()
    )

    # 3. Servo-Parameter laden (Flache YAML!)
    servo_yaml = load_yaml('ros2_description', 'launch/servo_config.yaml')
    
    # Namespace-Zuweisung für den C++ Node
    servo_params = {"moveit_servo": servo_yaml}

# 3. Der Servo-Node mit manuell eingetippten Parametern
    servo_node = Node(
        package="moveit_servo",
        executable="servo_node_main",
        # Wir geben dem Node keinen Namen, damit er seinen internen Standardnamen nutzt
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
        # Hier ist der entscheidende Teil: Wir erzwingen die Parameter über ros_args
        ros_arguments=[
            '--ros-args',
            '-p', 'planning_group_name:=kr2_arm',
            '-p', 'ee_frame_name:=end_effector',
            '-p', 'robot_link_command_frame:=end_effector',
            '-p', 'moveit_servo.planning_group_name:=kr2_arm', # Doppelt hält besser
            '-p', 'moveit_servo.ee_frame_name:=end_effector',
            '-p', 'moveit_servo.robot_link_command_frame:=end_effector',
        ],
        output="screen",
    )

    # 5. Standard Joy-Node
    joy_node = Node(
        package='joy', 
        executable='joy_node', 
        name='joy_node',
        parameters=[{'deadzone': 0.1}]
    )

    # 6. Dein Python-Skript (Bridge)
    joy_bridge = Node(
        package='ros2_description', 
        executable='joy_to_servo.py',
        name='joy_to_servo_node'
    )

    return LaunchDescription([
        servo_node,
        joy_node,
        joy_bridge
    ])