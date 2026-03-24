import rclpy
from rclpy.node import Node
from kr_msgs.msg import FollowLinear
from kr_msgs.srv import MoveJoint
from griplink_interfaces.action import Grip, Release #ch
from rclpy.action import ActionClient #ch
import sys
import termios
import tty

class FollowLinearPublisher(Node):
    def __init__(self):
        super().__init__('follow_linear_publisher')
        self.publisher_ = self.create_publisher(FollowLinear, "/kr/motion/follow_linear", 10)
        # Service Client für Joint-Bewegung
        self.move_joint_cli = self.create_client(
            MoveJoint,
            '/kr/motion/move_joint'
        )

        while not self.move_joint_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /kr/motion/move_joint service...')
            
        #GRIPLINK ActionClients
        self.grip_client = ActionClient(self, Grip, '/griplink_node/grip')
        self.release_client = ActionClient(self, Release, '/griplink_node/release')
        self.gripper_port = 0
        self.gripper_index = 7  # Preset7


    def move_to_position(self, pos, rot, tvalue=200.0, bvalue=2000.0):
        """
        Fährt den Roboter zu einer gegebenen Position und Orientierung.

        :param pos: [x, y, z] in mm
        :param rot: [roll, pitch, yaw] in Grad
        :param tvalue: Tracking-Geschwindigkeit in mm/s
        :param bvalue: Blend-Beschleunigung in mm/s^2
        """
        msg = FollowLinear()
        msg.pos = pos
        msg.rot = rot
        msg.ref = FollowLinear.WORLD
        msg.ttype = FollowLinear.TT_VEL
        msg.tvalue = tvalue
        msg.bpoint = FollowLinear.BP_STOP
        msg.btype = FollowLinear.BT_ACC
        msg.bvalue = bvalue

        print(f"Moving to position: {pos} with rotation: {rot}")
        self.publisher_.publish(msg)

    def move_to_joints(self, joints):
        req = MoveJoint.Request()
        req.jsconf = joints

        req.ttype = 1
        req.tvalue = 7.
        req.bpoint = 0
        req.btype = 1
        req.bvalue = 4.
        req.sync = 0.
        req.chaining = 1

        self.get_logger().info(f"MoveJoint -> joints={joints}")
        future = self.move_joint_cli.call_async(req)

        # Optional: Callback statt polling
        future.add_done_callback(self._move_joint_response)

    def _move_joint_response(self, future):
        try:
            future.result()
            self.get_logger().info("MoveJoint successful")
        except Exception as e:
            self.get_logger().error(f"MoveJoint failed: {e}")
            
            # --- GRIPLINK Aktionen ---
    def grip(self):
        if not self.grip_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Grip action server not available!')
            return

        goal_msg = Grip.Goal()
        goal_msg.port = self.gripper_port
        goal_msg.index = self.gripper_index
        self.get_logger().info(f"GRIP -> port {self.gripper_port}, index {self.gripper_index}")

        goal_future = self.grip_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, goal_future)

        goal_handle = goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Grip goal rejected!')
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result
        self.get_logger().info(f"Grip result: {result.status}, {result.message}")

    def release(self):
        if not self.release_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Release action server not available!')
            return

        goal_msg = Release.Goal()
        goal_msg.port = self.gripper_port
        goal_msg.index = self.gripper_index
        self.get_logger().info(f"RELEASE -> port {self.gripper_port}, index {self.gripper_index}")

        goal_future = self.release_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, goal_future)

        goal_handle = goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Release goal rejected!')
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result
        self.get_logger().info(f"Release result: {result.status}, {result.message}")
	

def get_key():
    """Erfasst eine einzelne Tastatureingabe ohne Enter."""
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        key = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return key


def main(args=None):
    rclpy.init(args=args)
    node = FollowLinearPublisher()
    
    # Definiere verschiedene Zielpositionen für unterschiedliche Tasten
    key_positions = {
        '1': {'pos': [512.9, 577.5, 80.5], 'rot': [-180.0, 0.0, -90.0]},
        '2': {'pos': [512.9, 577.5, 150.0], 'rot': [-180.0, 0.0, -90.0]},
        '4': {'pos': [824.0, -292.0, 416.0], 'rot': [180.0, 0.0, 0.0]},
        '5': {'pos': [824.0, -292.0, 328.0], 'rot': [180.0, 0.0, 0.0]},
        # Hier kannst du weitere Tasten und Positionen hinzufügen
    }
    joint_config_2 = [243., -60., 158., 76., -155., -47., 125.]
    
    print("Tastendrucksteuerung:")
    print(" - '1' -> Position 1")
    print(" - '2' -> Position 2")
    print(" - '3' -> MoveJoint Joint-Konfiguration")
    print(" - '4' -> Position 4")
    print(" - '5' -> Position 5")

    print(" - '8' -> GRIP (Greifen)")
    print(" - '9' -> RELEASE (Öffnen)")
    print(" - 'q' -> Beenden")
    
    try:
        while rclpy.ok():
            key = get_key().lower()
            if key == 'q':
                break
            elif key == '3':
                node.move_to_joints(joint_config_2)
            elif key in key_positions:
                target = key_positions[key]
                node.move_to_position(target['pos'], target['rot'])
            elif key == '8':
                node.grip()
            elif key == '9':
                node.release()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
