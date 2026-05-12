import rclpy
from rclpy.node import Node
from kr_msgs.msg import FollowLinear
from kr_msgs.srv import MoveJoint
from griplink_interfaces.action import Grip, Release
from rclpy.action import ActionClient
import sys
import termios
import tty
import time

class Connect4Robot(Node):
    def __init__(self):
        super().__init__('connect4_robot')
        
        self.publisher_ = self.create_publisher(FollowLinear, "/kr/motion/follow_linear", 10)
        self.grip_client = ActionClient(self, Grip, '/griplink_node/grip')
        self.release_client = ActionClient(self, Release, '/griplink_node/release')

        self.gripper_port = 0
        self.gripper_index = 7 

        # --- Positionen & Offsets ---
        self.base_pos_coin = [498.0, 472.2, 80.0]  
        self.base_rot_coin = [-180.0, 0.0, -90.0]
        self.base_pos_grid = [824.0, -292.0, 328.0]  
        self.base_rot_grid = [180.0, 0.0, 0.0]

        self.key_offsets = {'1': 105, '2': 70, '3': 35, '4': 0, '5': -35, '6': -70, '7': -105}

        # --- Spiellogik Status ---
        self.coin_index = 0
        self.coin_spacing_x = 37.0
        self.coin_spacing_y = -50.0
        self.red_offset_y = -214.0 
        self.next_color_is_yellow = True
        self.game_active = False
        self.stone_ready = False

    def move_to_position(self, pos, rot, tvalue=200.0, bvalue=2000.0):
        msg = FollowLinear()
        msg.pos, msg.rot = pos, rot
        msg.ref = FollowLinear.WORLD
        msg.ttype, msg.tvalue = FollowLinear.TT_VEL, tvalue
        msg.bpoint, msg.btype, msg.bvalue = FollowLinear.BP_STOP, FollowLinear.BT_ACC, bvalue
        self.publisher_.publish(msg)

    def _execute_gripper_action(self, client_type):
        client = self.grip_client if client_type == "grip" else self.release_client
        if not client.wait_for_server(timeout_sec=2.0): return
        goal_msg = Grip.Goal() if client_type == "grip" else Release.Goal()
        goal_msg.port, goal_msg.index = self.gripper_port, self.gripper_index
        future = client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        if future.result().accepted:
            res_future = future.result().get_result_async()
            rclpy.spin_until_future_complete(self, res_future)

    def pick_next_coin(self):
        col, row = self.coin_index % 5, self.coin_index // 5
        coin_pos = self.base_pos_coin.copy()
        coin_pos[0] += col * self.coin_spacing_x
        coin_pos[1] += row * self.coin_spacing_y
        if not self.next_color_is_yellow: coin_pos[1] += self.red_offset_y

        pos_above = coin_pos.copy()
        pos_above[2] += 100.0
        
        self.move_to_position(pos_above, self.base_rot_coin)
        time.sleep(4)
        self.move_to_position(coin_pos, self.base_rot_coin)
        time.sleep(1)
        self._execute_gripper_action("grip")
        time.sleep(0.5)
        self.move_to_position(pos_above, self.base_rot_coin)
        time.sleep(1)

        pos_over_grid = self.base_pos_grid.copy()
        pos_over_grid[2] += 100.0
        self.move_to_position(pos_over_grid, self.base_rot_grid)
        time.sleep(4)

        self.next_color_is_yellow = not self.next_color_is_yellow
        if self.next_color_is_yellow: self.coin_index += 1

    def execute_turn(self, key):
        if not self.game_active or not self.stone_ready: return

        y_offset = self.key_offsets[key]
        target_pos = self.base_pos_grid.copy()
        target_pos[1] += y_offset

        print(f"-> Spalte {key}") # Einzige Bestätigung während des Zugs
        
        self.move_to_position(target_pos, self.base_rot_grid)
        time.sleep(1)
        self._execute_gripper_action("release")
        time.sleep(0.5)

        pos_up = self.base_pos_grid.copy()
        pos_up[2] += 100.0
        self.move_to_position(pos_up, self.base_rot_grid)
        time.sleep(2)

        self.pick_next_coin()
        self.stone_ready = True

    def start_game(self):
        print("Spielmodus aktiv.")
        self.game_active = True
        self._execute_gripper_action("release") 
        self.pick_next_coin()
        self.stone_ready = True
        print("Stein bereit (1-7 wählen).")

def get_key():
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
    node = Connect4Robot()

    print("\n[Vier Gewinnt - 1-7 Spalte | S Start | X Stopp | C Exit]")

    try:
        while rclpy.ok():
            key = get_key().lower()
            if key == 'c': break
            elif key == 's': node.start_game()
            elif key == 'x':
                node.game_active = False
                print("Spiel gestoppt.")
            elif key in node.key_offsets:
                node.execute_turn(key)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()