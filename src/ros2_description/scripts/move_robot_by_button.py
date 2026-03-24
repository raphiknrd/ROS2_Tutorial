
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
import tf_transformations
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from rclpy.action import ActionClient
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint
from shape_msgs.msg import SolidPrimitive

class RobotControlNode(Node):
    def __init__(self):
        super().__init__('robot_control_node')
        # Verbindung zum MoveIt Action Server (Name aus deiner ros2 action list)
        self._action_client = ActionClient(self, MoveGroup, 'move_action')
        
        # --- KONFIGURATION DER POSITIONEN IN MM UND GRAD ---
        # Format: (X_mm, Y_mm, Z_mm, Roll, Pitch, Yaw)
        self.positions = {
            '1': (-200, 0, 1400, 0.0, -90.0, 0.0),
            '2': (-800, 600, 350, 90.0, 90.0, 180.0),
            '3': (800, 600, 150, 0.0, 180.0, 0.0),
            '4': (600, -400, 800, 0.0, 180.0, 0.0),
        }
        
        self.get_logger().info('Robot Control Node (Millimeter-Modus) gestartet.')

    def send_goal(self, coords):
        # 1. Umrechnung von mm in Meter (für MoveIt intern)
        x_mm, y_mm, z_mm, r_deg, p_deg, yaw_deg = coords
        x = x_mm / 1000.0
        y = y_mm / 1000.0
        z = z_mm / 1000.0

        if not self._action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Action Server /move_action nicht erreichbar!')
            return

        goal_msg = MoveGroup.Goal()
        goal_msg.request.group_name = 'kr2_arm' # Dein Gruppenname aus dem Log

        # Orientierung berechnen
        q = tf_transformations.quaternion_from_euler(
            math.radians(r_deg), math.radians(p_deg), math.radians(yaw_deg)
        )

        # --- POSITION CONSTRAINT ---
        pos_con = PositionConstraint()
        pos_con.header.frame_id = 'world'
        pos_con.link_name = 'end_effector' # Dein Endeffektor-Link
        
        s = SolidPrimitive()
        s.type = SolidPrimitive.BOX
        s.dimensions = [0.005, 0.005, 0.005] # 5mm Toleranzfenster
        
        target_pose = Pose()
        target_pose.position.x = x
        target_pose.position.y = y
        target_pose.position.z = z
        
        pos_con.constraint_region.primitives.append(s)
        pos_con.constraint_region.primitive_poses.append(target_pose)
        pos_con.weight = 1.0

        # --- ORIENTATION CONSTRAINT ---
        ori_con = OrientationConstraint()
        ori_con.header.frame_id = 'world'
        ori_con.link_name = 'end_effector'
        ori_con.orientation.x, ori_con.orientation.y, ori_con.orientation.z, ori_con.orientation.w = q
        ori_con.absolute_x_axis_tolerance = 0.1
        ori_con.absolute_y_axis_tolerance = 0.1
        ori_con.absolute_z_axis_tolerance = 0.1
        ori_con.weight = 1.0

        # Alles verpacken
        goal_constraints = Constraints()
        goal_constraints.position_constraints.append(pos_con)
        goal_constraints.orientation_constraints.append(ori_con)
        goal_msg.request.goal_constraints.append(goal_constraints)
        
        # Planungsparameter
        goal_msg.request.allowed_planning_time = 5.0
        goal_msg.request.num_planning_attempts = 10

        self.get_logger().info(f'Sende Ziel: X={x_mm}mm, Y={y_mm}mm, Z={z_mm}mm')
        self._action_client.send_goal_async(goal_msg)

def main(args=None):
    rclpy.init(args=args)
    node = RobotControlNode()

    print(" Tastenbelegung:")
    print(" 1: Posotion 1")
    print(" 2: Position 2")
    print(" 3: Position 3")
    print(" 4: Position 4")
    print(" q: Programm beenden")
    print("-" * 40)

    try:
        while rclpy.ok():
            choice = input("Wähle Position (1-4) oder 'q': ").strip().lower()
            
            if choice == 'q':
                print("Beende Steuerung...")
                break
            elif choice in node.positions:
                node.send_goal(node.positions[choice])
                # Kurz spinnen, um die Action-Anfrage abzusenden
                rclpy.spin_once(node, timeout_sec=0.1)
            else:
                print("Eingabe ungültig!")

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()