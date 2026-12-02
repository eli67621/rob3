import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from robx7_interfaces.msg import HardwareStatus
from std_srvs.srv import SetBool

class MonitorNode(Node):
    def __init__(self):
        super().__init__('monitor_node')
        
        self.declare_parameter('umbral_temperatura', 50)
        self.umbral_temperatura = self.get_parameter('umbral_temperatura').value
        self.get_logger().info(f'Nodo Monitor iniciado. Umbral configurado: {self.umbral_temperatura}°C')

        self.ultima_temp = 0
        self.ultimos_motores = False

        self.subscription = self.create_subscription(
            HardwareStatus,
            '/hardware_status',
            self.status_callback,
            10
        )

        self.srv = self.create_service(SetBool, '/check_system', self.check_system_callback)

    def status_callback(self, msg):
        self.ultima_temp = msg.temperatura
        self.ultimos_motores = msg.motores_listos

        if self.ultima_temp > self.umbral_temperatura:
            self.get_logger().warn(
                f'¡ADVERTENCIA! Temp actual ({self.ultima_temp}°C) excede el umbral ({self.umbral_temperatura}°C).'
            )

    def check_system_callback(self, request, response):
        if self.ultima_temp <= self.umbral_temperatura and self.ultimos_motores:
            response.success = True
            response.message = f"Autorización de movimiento concedida (Temp: {self.ultima_temp}°C, Motores: OK)"
        else:
            response.success = False
            response.message = f"Bloqueo de seguridad (Temp: {self.ultima_temp}°C, Motores: {self.ultimos_motores})"
        return response

def main(args=None):
    rclpy.init(args=args)
    node = MonitorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
