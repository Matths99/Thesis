import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from pi3hat_moteus_int_msgs.msg import OmniMulinexCommand
from std_msgs.msg import Header
from builtin_interfaces.msg import Time

class CmdVelToOmni(Node):
    def __init__(self):
        super().__init__('cmdvel_to_omni')
        
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.publisher = self.create_publisher(
            OmniMulinexCommand,
            '/omni_control/command',
            10
        )

    def cmd_vel_callback(self, msg: Twist):
        omni_msg = OmniMulinexCommand()
        
        # Header con timestamp corrente
        omni_msg.header.stamp = self.get_clock().now().to_msg()
        omni_msg.header.frame_id = "base_link"

        # Riempimento dei comandi
        omni_msg.v_x = msg.linear.x
        omni_msg.v_y = msg.linear.y
        omni_msg.omega = msg.angular.z
        omni_msg.height_rate = 0.0  # oppure un valore fisso o da aggiungere via altro input

        self.publisher.publish(omni_msg)

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToOmni()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
