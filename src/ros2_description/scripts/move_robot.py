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
        # Name deines Action-Servers aus 'ros2 action list'
        self._action_client = ActionClient(self, MoveGroup, 'move_action')
        self.get_logger().info('Robot Control Node gestartet. Warte auf /move_action...')

    def send_goal(self, x, y, z, r_deg, p_deg, yaw_deg):
        self.get_logger().info('Warte auf Server...')
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('FEHLER: Action Server /move_action nicht gefunden!')
            return

        goal_msg = MoveGroup.Goal()
        goal_msg.request.group_name = 'kr2_arm'

        # Euler-Winkel (Grad) in Quaternions umrechnen
        q = tf_transformations.quaternion_from_euler(
            math.radians(r_deg), math.radians(p_deg), math.radians(yaw_deg)
        )

        # --- POSITION CONSTRAINT ---
        pos_con = PositionConstraint()
        pos_con.header.frame_id = 'world'
        pos_con.link_name = 'end_effector' # DEIN LINK-NAME
        
        # Erstelle eine kleine Ziel-Box (Toleranzbereich)
        s = SolidPrimitive()
        s.type = SolidPrimitive.BOX
        s.dimensions = [0.01, 0.01, 0.01] # 1cm Toleranz
        
        target_pose = Pose()
        target_pose.position.x = float(x)
        target_pose.position.y = float(y)
        target_pose.position.z = float(z)
        
        pos_con.constraint_region.primitives.append(s)
        pos_con.constraint_region.primitive_poses.append(target_pose)
        pos_con.weight = 1.0

        # --- ORIENTATION CONSTRAINT ---
        ori_con = OrientationConstraint()
        ori_con.header.frame_id = 'world'
        ori_con.link_name = 'end_effector' 
        ori_con.orientation.x = q[0]
        ori_con.orientation.y = q[1]
        ori_con.orientation.z = q[2]
        ori_con.orientation.w = q[3]
        ori_con.absolute_x_axis_tolerance = 0.1
        ori_con.absolute_y_axis_tolerance = 0.1
        ori_con.absolute_z_axis_tolerance = 0.1
        ori_con.weight = 1.0

        # Constraints an die Anfrage hängen
        goal_constraints = Constraints()
        goal_constraints.position_constraints.append(pos_con)
        goal_constraints.orientation_constraints.append(ori_con)
        goal_msg.request.goal_constraints.append(goal_constraints)
        
        # Planungsparameter (Wichtig gegen Timeouts)
        goal_msg.request.allowed_planning_time = 5.0
        goal_msg.request.num_planning_attempts = 10

        self.get_logger().info(f'Sende Ziel: Pos({x},{y},{z}) Rot({r_deg},{p_deg},{yaw_deg})')
        self._action_client.send_goal_async(goal_msg)

def main(args=None):
    rclpy.init(args=args)
    node = RobotControlNode()
    
    # BEISPIEL: Fahre zu X=0.3, Y=0.0, Z=0.4
    # Kopf schaut nach unten (Pitch 90 Grad)
    node.send_goal(0.3, 0.0, 0.4, 0.0, 90.0, 0.0)
    
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()