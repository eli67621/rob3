import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool

class OperadorNode(Node):
    def __init__(self):
        super().__init__('operador_node')
        self.cli = self.create_client(SetBool, '/check_system')
        
        self.get_logger().info('Esperando disponibilidad del servicio /check_system...')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Servicio aun no disponible, reintentando...')
        
        self.get_logger().info('Servicio /check_system ENCONTRADO.')
        self.timer = self.create_timer(3.0, self.send_request)

    def send_request(self):
        req = SetBool.Request()
        req.data = True
        future = self.cli.call_async(req)
        future.add_done_callback(self.response_callback)

    def response_callback(self, future):
        try:
            response = future.result()
            self.get_logger().info(f'Respuesta del Monitor: "{response.message}"')
        except Exception as e:
            self.get_logger().error(f'Error en la llamada al servicio: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = OperadorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
