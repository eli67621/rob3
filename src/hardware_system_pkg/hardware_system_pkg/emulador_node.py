import rclpy
from rclpy.node import Node
import random
from robx7_interfaces.msg import HardwareStatus 

class EmuladorNode(Node):
    def __init__(self):
        super().__init__('emulador_node')
        self.publisher_ = self.create_publisher(HardwareStatus, '/hardware_status', 10)
        self.timer = self.create_timer(1.0, self.timer_callback)
        self.get_logger().info('Nodo Emulador de Hardware iniciado.')

    def timer_callback(self):
        msg = HardwareStatus()
        msg.temperatura = random.randint(30, 90)
        msg.motores_listos = random.choice([True, True, False])
        
        if msg.temperatura < 50:
            msg.debug_msg = "Operacion normal"
        elif msg.temperatura <= 75:
            msg.debug_msg = "Calentando"
        else:
            msg.debug_msg = "Fallo de sensor"

        self.publisher_.publish(msg)
        self.get_logger().info(
            f'Publicando: Temp={msg.temperatura}°C, Motores={msg.motores_listos}, Msg="{msg.debug_msg}"'
        )

def main(args=None):
    rclpy.init(args=args)
    node = EmuladorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
