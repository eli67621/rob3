import json
import math
import time
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class MobileTaskFSM(Node):
    def __init__(self):
        super().__init__('task_fsm_node')

        self.cmd_pub = self.create_publisher(Twist, '/diff_drive_controller/cmd_vel_unstamped', 10)
        self.marker_pub = self.create_publisher(Marker, '/fsm_marker', 10)
        self.state_pub = self.create_publisher(String, '/fsm_state', 10)

        self.create_subscription(String, '/detected_objects', self.vision_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.odom_callback, 10)

        # Estado del robot
        self.rx = 0.0
        self.ry = 0.0
        self.ryaw = 0.0
        self.odom_ready = False

        self.scan_ranges = None
        self.scan_angle_min = -1.5708
        self.scan_angle_inc = 0.0175

        self.detected_objects = []
        self.vision_metrics = {}
        self.visited_ids = set()
        self.current_target = None

        # FSM y metricas
        self.state = 'INICIO'
        self.state_start_time = time.time()
        self.mission_start_time = time.time()
        self.total_distance = 0.0
        self.prev_x = None
        self.prev_y = None
        self.replans_count = 0
        self.arrival_errors = []
        self.color_priority = {'rojo': 1, 'verde': 2, 'azul': 3}
        self.arrival_radius = 0.34
        self.total_expected_objects = 4

        self.create_timer(0.1, self.control_loop)
        self.get_logger().info('FSM de Robot Movil iniciada. Estado: INICIO')

    def odom_callback(self, msg: Odometry):
        self.rx = msg.pose.pose.position.x
        self.ry = msg.pose.pose.position.y
        self.ryaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if self.prev_x is not None:
            self.total_distance += math.hypot(self.rx - self.prev_x, self.ry - self.prev_y)
        self.prev_x = self.rx
        self.prev_y = self.ry
        self.odom_ready = True

    def scan_callback(self, msg: LaserScan):
        self.scan_ranges = np.array(msg.ranges, dtype=np.float32)
        self.scan_angle_min = msg.angle_min
        self.scan_angle_inc = msg.angle_increment

    def vision_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.detected_objects = data.get('objetos', [])
            self.vision_metrics = data.get('metricas', {})
        except Exception:
            pass

    def _publish_marker(self):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'fsm'
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.z = 0.45
        m.scale.z = 0.14
        m.color.a = 1.0
        m.color.r = 0.1
        m.color.g = 0.95
        m.color.b = 0.2
        target_txt = self.current_target['id'] if self.current_target else 'ninguno'
        m.text = f'FSM: {self.state} | Obj: {target_txt} ({len(self.visited_ids)}/{self.total_expected_objects})'
        self.marker_pub.publish(m)

        s = String()
        s.data = self.state
        self.state_pub.publish(s)

    def _stop_robot(self):
        self.cmd_pub.publish(Twist())

    def _transition(self, new_state):
        if self.state != new_state:
            self.get_logger().info(f'[FSM] {self.state} -> {new_state}')
            self.state = new_state
            self.state_start_time = time.time()

    def _select_next_target(self):
        candidates = [o for o in self.detected_objects if o['id'] not in self.visited_ids]
        if not candidates:
            return None
        candidates.sort(key=lambda o: (
            self.color_priority.get(o['clase_ia'], 9),
            math.hypot(o['x'] - self.rx, o['y'] - self.ry)
        ))
        return candidates[0]

    def _compute_obstacle_repulsion(self):
        if self.scan_ranges is None or len(self.scan_ranges) == 0:
            return 0.0, 9.9

        n = len(self.scan_ranges)
        angles = self.scan_angle_min + np.arange(n) * self.scan_angle_inc
        valid = np.isfinite(self.scan_ranges) & (self.scan_ranges > 0.12) & (self.scan_ranges < 1.1)

        front_mask = valid & (np.abs(angles) < 0.45)
        min_front = float(np.min(self.scan_ranges[front_mask])) if np.any(front_mask) else 9.9

        rep_ang = 0.0
        for r, a in zip(self.scan_ranges[valid], angles[valid]):
            if r < 0.85:
                weight = (0.85 - r) / 0.85
                # Empuja lejos del obstaculo
                rep_ang -= math.copysign(weight * 1.4, a if abs(a) > 0.05 else 0.1)
        return rep_ang, min_front

    def control_loop(self):
        self._publish_marker()
        elapsed = time.time() - self.state_start_time

        if self.state == 'INICIO':
            self._stop_robot()
            if self.odom_ready and self.scan_ranges is not None and elapsed > 1.5:
                self.mission_start_time = time.time()
                self._transition('DETECTAR')

        elif self.state == 'DETECTAR':
            target = self._select_next_target()
            if target is not None:
                self._stop_robot()
                self.current_target = target
                self.get_logger().info(
                    f"Objetivo seleccionado: {target['id']} (Clase IA: {target['clase_ia']}) en ({target['x']}, {target['y']})"
                )
                self._transition('PLANIFICAR_NAVEGAR')
            else:
                # Si ya visito todos los esperados o llevo mas de 14s buscando sin nuevos objetos
                if len(self.visited_ids) >= self.total_expected_objects or elapsed > 45.0:
                    self._stop_robot()
                    self._transition('FIN')
                else:
                    # Giro suave de exploracion para barrer con la camara
                    cmd = Twist()
                    cmd.angular.z = 0.65
                    self.cmd_pub.publish(cmd)

        elif self.state == 'PLANIFICAR_NAVEGAR':
            # Actualizar coordenadas refinadas del objetivo si sigue visible
            for o in self.detected_objects:
                if o['id'] == self.current_target['id']:
                    self.current_target = o
                    break

            dx = self.current_target['x'] - self.rx
            dy = self.current_target['y'] - self.ry
            dist = math.hypot(dx, dy)

            if dist <= self.arrival_radius:
                self._stop_robot()
                self._transition('VERIFICAR')
                return

            if elapsed > 28.0:
                self.replans_count += 1
                self.get_logger().warn('Tiempo agotado hacia objetivo -> RECUPERACION')
                self._transition('RECUPERACION')
                return

            rep_ang, min_front = self._compute_obstacle_repulsion()
            if min_front < 0.30 and dist > 0.42:
                self.replans_count += 1
                self.get_logger().warn(f'Obstaculo frontal cercano ({min_front:.2f}m) -> RECUPERACION')
                self._transition('RECUPERACION')
                return

            desired_yaw = math.atan2(dy, dx)
            err_yaw = math.atan2(math.sin(desired_yaw - self.ryaw), math.cos(desired_yaw - self.ryaw))

            ang_vel = 1.6 * err_yaw + rep_ang
            ang_vel = float(np.clip(ang_vel, -1.2, 1.2))

            lin_vel = 0.32 * max(0.2, math.cos(err_yaw))
            if min_front < 0.65:
                lin_vel *= 0.55

            cmd = Twist()
            cmd.linear.x = float(lin_vel)
            cmd.angular.z = ang_vel
            self.cmd_pub.publish(cmd)

        elif self.state == 'VERIFICAR':
            self._stop_robot()
            dx = self.current_target['x'] - self.rx
            dy = self.current_target['y'] - self.ry
            final_dist = math.hypot(dx, dy)
            self.visited_ids.add(self.current_target['id'])
            self.arrival_errors.append(final_dist)
            self.get_logger().info(
                f"LLEGADA VERIFICADA a {self.current_target['id']} | Error radial: {final_dist:.3f} m"
            )
            self.current_target = None
            if len(self.visited_ids) >= self.total_expected_objects:
                self._transition('FIN')
            else:
                self._transition('DETECTAR')

        elif self.state == 'RECUPERACION':
            cmd = Twist()
            if elapsed < 1.2:
                cmd.linear.x = -0.18
                cmd.angular.z = 0.0
                self.cmd_pub.publish(cmd)
            elif elapsed < 2.6:
                cmd.linear.x = 0.0
                cmd.angular.z = 0.75
                self.cmd_pub.publish(cmd)
            else:
                self._stop_robot()
                self._transition('PLANIFICAR_NAVEGAR')

        elif self.state == 'FIN':
            self._stop_robot()
            if elapsed < 0.25:
                total_time = time.time() - self.mission_start_time
                avg_err = float(np.mean(self.arrival_errors)) if self.arrival_errors else 0.0
                self.get_logger().info('==================================================')
                self.get_logger().info('       REPORTE FINAL DE MISION (SECCION 2.5)      ')
                self.get_logger().info('==================================================')
                self.get_logger().info(f'Objetos visitados      : {len(self.visited_ids)}/{self.total_expected_objects}')
                self.get_logger().info(f'Error radial promedio  : {avg_err:.3f} m (umbral <= {self.arrival_radius} m)')
                self.get_logger().info(f'Tiempo total corrida   : {total_time:.2f} s')
                self.get_logger().info(f'Longitud trayectoria   : {self.total_distance:.2f} m')
                self.get_logger().info(f'Replanificaciones LiDAR: {self.replans_count}')
                self.get_logger().info(f'Metricas Vision/IA     : {self.vision_metrics}')
                self.get_logger().info('==================================================')


def main(args=None):
    rclpy.init(args=args)
    node = MobileTaskFSM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
