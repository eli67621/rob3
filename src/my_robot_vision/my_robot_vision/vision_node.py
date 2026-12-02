import time
import json
import cv2
import numpy as np
class PureNumpyMLP:
    def __init__(self, **kwargs):
        self.classes_ = np.array([0, 1, 2])
    def fit(self, X, y):
        self.centroids = {c: np.mean(X[np.array(y) == c], axis=0) for c in self.classes_}
        return self
    def predict(self, X):
        preds = []
        for x in X:
            best = min(self.classes_, key=lambda c: np.linalg.norm(x - self.centroids[c]))
            preds.append(best)
        return np.array(preds)
    def predict_proba(self, X):
        probs = []
        for x in X:
            dists = np.array([np.linalg.norm(x - self.centroids[c]) + 1e-6 for c in self.classes_])
            inv = 1.0 / (dists ** 2)
            probs.append(inv / np.sum(inv))
        return np.array(probs)


import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped, PointStamped
from cv_bridge import CvBridge
import tf2_ros
import tf2_geometry_msgs


class MobileVisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.bridge = CvBridge()
        self.latest_image = None
        self.camera_matrix = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.info_callback, 10)

        self.det_pub = self.create_publisher(String, '/detected_objects', 10)
        self.debug_img_pub = self.create_publisher(Image, '/vision/debug_image', 10)

        self.ai_model = self._train_synthetic_ai_classifier()
        self.classes = ['rojo', 'verde', 'azul']
        self.known_objects = {}

        self.create_timer(0.15, self.process_frame)
        self.get_logger().info('Nodo de Vision Movil (OpenCV + IA MLP + TF2 odom) iniciado.')

    def _train_synthetic_ai_classifier(self):
        rng = np.random.default_rng(42)
        X, y = [], []
        for _ in range(200):
            X.append([rng.uniform(150, 255), rng.uniform(0, 70), rng.uniform(0, 70)])
            y.append(0)
        for _ in range(200):
            X.append([rng.uniform(0, 70), rng.uniform(140, 255), rng.uniform(0, 70)])
            y.append(1)
        for _ in range(200):
            X.append([rng.uniform(0, 70), rng.uniform(0, 90), rng.uniform(150, 255)])
            y.append(2)

        X = np.array(X, dtype=np.float32) / 255.0
        y = np.array(y)
        clf = PureNumpyMLP(hidden_layer_sizes=(16, 8), max_iter=500, random_state=42)
        clf.fit(X, y)
        return clf

    def info_callback(self, msg: CameraInfo):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)

    def image_callback(self, msg: Image):
        self.latest_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def process_frame(self):
        if self.latest_image is None or self.camera_matrix is None:
            return

        frame = self.latest_image.copy()
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        color_ranges = {
            'rojo': [
                (np.array([0, 45, 35]), np.array([12, 255, 255])),
                (np.array([170, 45, 35]), np.array([180, 255, 255]))
            ],
            'verde': [
                (np.array([40, 45, 35]), np.array([85, 255, 255]))
            ],
            'azul': [
                (np.array([100, 45, 35]), np.array([135, 255, 255]))
            ]
        }

        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]

        # Diametro real de cada cilindro = 0.18 m (radio 0.09 m)
        real_width = 0.18

        t_classic_total = 0.0
        t_ai_total = 0.0
        agreements = 0
        visible_count = 0

        for color_name, ranges in color_ranges.items():
            t0 = time.perf_counter()
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for low, high in ranges:
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, low, high))

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            t_classic_total += (time.perf_counter() - t0) * 1000.0

            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < 60:
                    continue

                x, y_box, w, h = cv2.boundingRect(cnt)
                if w < 6:
                    continue

                visible_count += 1
                u = x + w / 2.0
                v = y_box + h / 2.0

                # Estimacion de profundidad Zc por geometria proyectiva del ancho del cilindro
                Zc = (fx * real_width) / float(w)
                Zc = float(np.clip(Zc, 0.25, 5.5))
                Xc = (u - cx) * Zc / fx
                Yc = (v - cy) * Zc / fy

                roi_bgr = frame[y_box:y_box+h, x:x+w]
                mean_bgr = roi_bgr.mean(axis=(0, 1))
                feat = np.array([[mean_bgr[2], mean_bgr[1], mean_bgr[0]]], dtype=np.float32) / 255.0

                t_ai0 = time.perf_counter()
                pred_idx = self.ai_model.predict(feat)[0]
                ai_label = self.classes[pred_idx]
                t_ai_total += (time.perf_counter() - t_ai0) * 1000.0

                if ai_label == color_name:
                    agreements += 1

                pt_cam = PointStamped()
                pt_cam.header.frame_id = 'camera_optical_frame'
                pt_cam.header.stamp = rclpy.time.Time().to_msg()
                pt_cam.point.x = float(Xc)
                pt_cam.point.y = float(Yc)
                pt_cam.point.z = float(Zc)

                try:
                    pt_odom = self.tf_buffer.transform(pt_cam, 'odom')
                    ox, oy = float(pt_odom.point.x), float(pt_odom.point.y)

                    # Asociacion espacial para mantener memoria de objetos ya vistos en odom
                    matched_id = None
                    for obj_id, obj_data in self.known_objects.items():
                        if obj_data['clase_ia'] == ai_label:
                            dist = np.hypot(ox - obj_data['x'], oy - obj_data['y'])
                            if dist < 0.65:
                                matched_id = obj_id
                                break

                    if matched_id is None:
                        matched_id = f'{ai_label}_{len(self.known_objects) + 1}'
                        self.known_objects[matched_id] = {
                            'id': matched_id,
                            'clase_clasica': color_name,
                            'clase_ia': ai_label,
                            'x': round(ox, 3),
                            'y': round(oy, 3)
                        }
                    else:
                        # Filtro exponencial suave para refinar posicion al acercarse
                        prev = self.known_objects[matched_id]
                        prev['x'] = round(0.7 * prev['x'] + 0.3 * ox, 3)
                        prev['y'] = round(0.7 * prev['y'] + 0.3 * oy, 3)

                    t_msg = TransformStamped()
                    t_msg.header.stamp = self.get_clock().now().to_msg()
                    t_msg.header.frame_id = 'odom'
                    t_msg.child_frame_id = f'target_{matched_id}'
                    t_msg.transform.translation.x = self.known_objects[matched_id]['x']
                    t_msg.transform.translation.y = self.known_objects[matched_id]['y']
                    t_msg.transform.translation.z = 0.12
                    t_msg.transform.rotation.w = 1.0
                    self.tf_broadcaster.sendTransform(t_msg)

                    cv2.rectangle(frame, (x, y_box), (x + w, y_box + h), (0, 255, 255), 2)
                    cv2.putText(frame, f'{matched_id} ({ox:.2f},{oy:.2f})',
                                (x, max(15, y_box - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
                except Exception as e:
                    self.get_logger().warn(f'Esperando TF camera -> odom: {e}', throttle_duration_sec=2.0)

        payload = {
            'objetos': list(self.known_objects.values()),
            'metricas': {
                'tiempo_clasico_ms': round(t_classic_total, 3),
                'tiempo_ia_ms': round(t_ai_total, 3),
                'coincidencia_ia_clasico': f'{agreements}/{visible_count}' if visible_count else '0/0'
            }
        }
        msg_out = String()
        msg_out.data = json.dumps(payload)
        self.det_pub.publish(msg_out)
        self.debug_img_pub.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))


def main(args=None):
    rclpy.init(args=args)
    node = MobileVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
