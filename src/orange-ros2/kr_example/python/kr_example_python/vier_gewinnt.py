import rclpy
from rclpy.node import Node
from kr_msgs.msg import FollowLinear
from kr_msgs.srv import MoveJoint
from griplink_interfaces.action import Grip, Release  # ch
from rclpy.action import ActionClient  # ch
import sys
import termios
import tty
import time


class FollowLinearPublisher(Node):
    def __init__(self):
        super().__init__('follow_linear_publisher')
        self.publisher_ = self.create_publisher(FollowLinear, "/kr/motion/follow_linear", 10)

        # Service Client für Joint-Bewegung
        self.move_joint_cli = self.create_client(MoveJoint, '/kr/motion/move_joint')
        while not self.move_joint_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /kr/motion/move_joint service...')

        # GRIPLINK ActionClients
        self.grip_client = ActionClient(self, Grip, '/griplink_node/grip')
        self.release_client = ActionClient(self, Release, '/griplink_node/release')
        self.gripper_port = 0
        self.gripper_index = 7  # Preset7

        # Basisposition und -rotation für den ersten Stein (Vom Roboter links vorne)
        self.base_pos_coin = [498.0, 472.2, 80.0]  
        self.base_rot_coin = [-180.0, 0.0, -90.0]

        # Basisposition und -rotation für das Grid
        self.base_pos_grid = [824.0, -292.0, 328.0]  
        self.base_rot_grid = [180.0, 0.0, 0.0]

        # Grid-Offsets
        self.key_offsets = {
            'q': 105, 'w': 70, 'e': 35, 'r': 0,
            't': -35, 'z': -70, 'u': -105 }

        # Zähler für den nächsten Stein
        self.coin_index = 0
        self.coin_spacing_x = 37.0  # Abstand der Steine in X-Richtung
        self.coin_spacing_y = -50.0  # Abstand der Reihen in Y-Richtung

        # Farbwechsel: True = nächster Stein Gelb, False = Rot
        self.next_color_is_yellow = True
        self.red_offset_y = -100.0  # Rote Steine liegen -100mm in Y

        self.game_active = False
        self.stone_ready = False
        self.selected_grid_position = None
        self.selected_grid_rotation = None

    def move_to_position(self, pos, rot, tvalue=200.0, bvalue=2000.0):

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
        req.tvalue = 7.0
        req.bpoint = 0
        req.btype = 1
        req.bvalue = 4.0
        req.sync = 0.0
        req.chaining = 1

        self.get_logger().info(f"MoveJoint -> joints={joints}")
        future = self.move_joint_cli.call_async(req)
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

    def pick_next_coin(self):

        # Spalte/Reihe für Grid
        col = self.coin_index % 5
        row = self.coin_index // 5

        # Basisposition Gelb
        coin_pos = self.base_pos_coin.copy()
        coin_pos[0] += col * self.coin_spacing_x          # X-Richtung
        coin_pos[1] += row * self.coin_spacing_y          # Y-Richtung

        # Farbwechsel: Rot = -100mm in Y
        if not self.next_color_is_yellow:
            coin_pos[1] += self.red_offset_y

        color = "Gelb" if self.next_color_is_yellow else "Rot"
        self.get_logger().info(f"Coin-Aufnahme: Stein #{self.coin_index + 1} ({color}) bei Position {coin_pos} (Reihe {row+1}, Spalte {col+1})")

        # 10 cm über Stein
        pos_above = coin_pos.copy()
        pos_above[2] += 100.0
        self.move_to_position(pos_above, self.base_rot_coin)
        time.sleep(4)

        # Herunterfahren auf Stein
        self.move_to_position(coin_pos, self.base_rot_coin)
        time.sleep(1)

        # Greifen
        self.grip()
        time.sleep(0.5)

        # Wieder 10 cm über Stein
        self.move_to_position(pos_above, self.base_rot_coin)
        time.sleep(1)

        # 10 cm über base_pos_grid fahren
        pos_over_grid = self.base_pos_grid.copy()
        pos_over_grid[2] += 100.0
        self.move_to_position(pos_over_grid, self.base_rot_grid)
        time.sleep(4)

        self.get_logger().info("Coin-Aufnahme abgeschlossen")

        # Farbflag umschalten
        self.next_color_is_yellow = not self.next_color_is_yellow

        # Wenn wir eine Gelb-Rot-Paar abgeschlossen haben, Zähler erhöhen
        if self.next_color_is_yellow:
            self.coin_index += 1

    def move_and_release_to_position(self, target_pos, target_rot):

        self.get_logger().info(f"Fahre zu Zielposition: {target_pos} mit Rotation: {target_rot}")
        
        # Fahren zur Zielposition
        self.move_to_position(target_pos, target_rot)
        time.sleep(1)

        # Greifer öffnen
        self.release()
        time.sleep(0.5)

        # 100 mm nach oben von base_pos_grid
        pos_up = self.base_pos_grid.copy()
        pos_up[2] += 100.0
        self.get_logger().info(f"Fahre 100 mm nach oben von Basisposition: {pos_up}")
        self.move_to_position(pos_up, self.base_rot_grid)
        time.sleep(2)
        self.get_logger().info("Coinabwurf abgeschlossen")

    def start_game(self):

        if self.game_active:
            self.get_logger().info("Spiel läuft bereits.")
            return

        self.get_logger().info("Spielmodus gestartet.")
        self.game_active = True

        # ersten Stein holen
        self.release()
        self.pick_next_coin()
        self.stone_ready = True
        self.get_logger().info("Erster Stein bereit. Bitte Spalte wählen.")

    def stop_game(self):

        self.get_logger().info("Spielmodus beendet.")
        self.game_active = False
        self.stone_ready = False

    def execute_turn(self, target_pos, target_rot):

        if not self.game_active:
            self.get_logger().info("Spielmodus nicht aktiv.")
            return

        if not self.stone_ready:
            self.get_logger().info("Kein Stein bereit.")
            return

        # Stein einwerfen
        self.move_and_release_to_position(target_pos, target_rot)
        self.get_logger().info("Stein eingeworfen.")

        # Nächsten Stein holen
        self.pick_next_coin()
        self.stone_ready = True
        self.get_logger().info("Nächster Stein bereit.")


def get_key():
    #Erfasst eine einzelne Tastatureingabe ohne Enter
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        key = sys.stdin.read(1)
    finally:
        rot1 = [-180.0, 0.0, -90.0]
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return key


def main(args=None):
    rclpy.init(args=args)
    node = FollowLinearPublisher()

    # Definiere verschiedene Zielpositionen für unterschiedliche Tasten
    key_positions = {
        '1': {'pos': [498.0, 472.2, 80.0], 'rot': [-180.0, 0.0, -90.0]},
        '2': {'pos': [498.0, 472.2, 180.0], 'rot': [-180.0, 0.0, -90.0]},
        '4': {'pos': [824.0, -292.0, 416.0], 'rot': [180.0, 0.0, 0.0]},
        '5': {'pos': [824.0, -292.0, 328.0], 'rot': [180.0, 0.0, 0.0]},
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
    print(" - '0' -> Greifroutine")
    print(" - 's' -> Spiel starten")
    print(" - 'x' -> Spiel stoppen")
    print(" - 'q w e r t z u' -> Spaltenwahl im Spielmodus")
    print(" - 'c' -> Beenden")

    try:
        while rclpy.ok():
            key = get_key().lower()
            if key == 'c':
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
            elif key == '0':
                node.pick_next_coin()
            elif key == 's':
                node.start_game()
            elif key == 'x':
                node.stop_game()
            elif key in node.key_offsets:
                y_offset = node.key_offsets[key]
                target_pos = node.base_pos_grid.copy()
                target_pos[1] += y_offset
                node.execute_turn(target_pos, node.base_rot_grid)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
