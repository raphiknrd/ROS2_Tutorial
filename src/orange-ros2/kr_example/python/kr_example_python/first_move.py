import rclpy
from rclpy.node import Node
from kr_msgs.msg import JogJoint  # Der richtige Nachrichtentyp

class JogJointPublisher(Node):
    def __init__(self):
        super().__init__('jog_joint_publisher')
        
        # Publisher für das Jogging-Topic
        self.publisher_ = self.create_publisher(JogJoint, '/kr/motion/jog_joint', 10)
        
        # Timer: 20 Hz entspricht einer Periode von 0.05 Sekunden
        self.timer_period = 0.05 
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        
        # Zähler und Status
        self.count = 0
        # 3 Sekunden bei 20 Hz = 60 Iterationen
        self.steps_per_phase = int(3.0 / self.timer_period) 
        
        self.get_logger().info('Starte Jogging-Bewegung...')

    def timer_callback(self):
        msg = JogJoint()
        
        if self.count < self.steps_per_phase:
            # Phase 1: 3 Sekunden in eine Richtung (20.0)
            msg.jsvel = [20.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            action = "Vorwärts"
        elif self.count < (2 * self.steps_per_phase):
            # Phase 2: 3 Sekunden in die Gegenrichtung (-20.0)
            msg.jsvel = [-20.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            action = "Rückwärts"
        else:
            # Ende: Roboter stoppen und Node beenden
            msg.jsvel = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            self.publisher_.publish(msg)
            self.get_logger().info('Bewegung abgeschlossen. Beende Node...')
            raise SystemExit # Beendet das Skript sauber

        self.publisher_.publish(msg)
        
        # Nur alle 20 Ticks ein Log ausgeben, damit das Terminal nicht zugespamt wird
        if self.count % 20 == 0:
            self.get_logger().info(f'Action: {action} (Step {self.count})')
            
        self.count += 1

def main(args=None):
    rclpy.init(args=args)
    node = JogJointPublisher()
    
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        # Bei manuellem Abbruch (Strg+C) Sicherheits-Stop senden
        stop_msg = JogJoint()
        stop_msg.jsvel = [0.0] * 7
        node.publisher_.publish(stop_msg)
        node.get_logger().info('Manueller Abbruch: Stop gesendet.')
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
