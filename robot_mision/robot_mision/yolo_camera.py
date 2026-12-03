#!/usr/bin/env python3
import os
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int32
from ultralytics import YOLO

# Clases COCO exigidas: oso de peluche, botella, taza, banana, celular
VALID_CLASSES = [77, 39, 41, 46, 67]


class YoloCamera(Node):
    def __init__(self):
        super().__init__('yolo_camera')

        self.declare_parameter('camera_index', 0)
        self.declare_parameter('model', '~/robot_ws/yolo11n.pt')
        self.declare_parameter('confidence', 0.45)
        self.declare_parameter('imgsz', 320)
        self.declare_parameter('show_window', False)
        self.declare_parameter('infer_every_seconds', 0.35)
        self.declare_parameter('always_active', False)  # True para probar solo; False con MissionNode

        self.conf = float(self.get_parameter('confidence').value)
        self.imgsz = int(self.get_parameter('imgsz').value)
        self.show = bool(self.get_parameter('show_window').value)
        self.interval = float(self.get_parameter('infer_every_seconds').value)
        self.always_active = bool(self.get_parameter('always_active').value)

        # Contrato exacto con MissionNode
        self.pub_class = self.create_publisher(Int32, '/detected_class', 10)
        self.sub_enable = self.create_subscription(
            Bool, '/scan_enable', self.on_scan_enable, 10
        )

        # Cámara USB
        cam_idx = int(self.get_parameter('camera_index').value)
        self.cap = cv2.VideoCapture(cam_idx, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f'No se pudo abrir la cámara {cam_idx}; prueba camera_index:=1')
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        # Carga de modelo YOLO y warm-up en CPU
        model_path = os.path.expanduser(str(self.get_parameter('model').value))
        self.get_logger().info(f'Cargando modelo YOLO desde {model_path}...')
        self.model = YOLO(model_path, task='detect')
        self.model.predict(
            np.zeros((480, 640, 3), dtype=np.uint8),
            imgsz=self.imgsz,
            verbose=False
        )

        self.scan_enabled = self.always_active
        self.last_infer = 0.0
        self.last_class = -1

        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'yolo_camera listo ({model_path}) | Clases COCO: {VALID_CLASSES}')

    def on_scan_enable(self, msg: Bool):
        if self.always_active:
            return
        new_state = bool(msg.data)
        if new_state and not self.scan_enabled:
            # Limpiar frames viejos del buffer de la cámara USB
            for _ in range(4):
                self.cap.grab()
            self.last_infer = 0.0
            self.get_logger().info('/scan_enable=True -> iniciando escaneo')
        elif not new_state and self.scan_enabled:
            self.get_logger().info('/scan_enable=False -> escaneo detenido')
        self.scan_enabled = new_state

    def tick(self):
        if not self.scan_enabled:
            return

        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('No se pudo leer un fotograma de la cámara')
            return

        now = time.monotonic()
        if now - self.last_infer >= self.interval:
            self.last_infer = now
            detected_id = -1
            try:
                result = self.model.predict(
                    frame,
                    imgsz=self.imgsz,
                    conf=self.conf,
                    classes=VALID_CLASSES,
                    verbose=False
                )[0]
                if result.boxes is not None and len(result.boxes) > 0:
                    best_idx = int(result.boxes.conf.argmax().item())
                    detected_id = int(result.boxes.cls[best_idx].item())
            except Exception as exc:
                self.get_logger().error(f'Error YOLO: {exc}')

            if detected_id != self.last_class:
                self.get_logger().info(f'Deteccion -> clase {detected_id}')
            self.last_class = detected_id
            self.pub_class.publish(Int32(data=detected_id))

        if self.show:
            text = f'CLASE ID: {self.last_class}' if self.last_class != -1 else 'SIN DETECCION (-1)'
            color = (0, 220, 0) if self.last_class != -1 else (0, 0, 255)
            cv2.putText(frame, text, (15, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.85, color, 2)
            cv2.imshow('ROS 2 - yolo_camera (q para cerrar)', frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.show = False
                cv2.destroyAllWindows()

    def destroy_node(self):
        self.cap.release()
        if self.show:
            cv2.destroyAllWindows()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloCamera()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()