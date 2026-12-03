import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int32, String

CLASS_TO_LEDS = {
    77: ("Oso de peluche", "1,0,0"),
    39: ("Botella", "0,1,0"),
    41: ("Taza", "0,0,1"),
    46: ("Banana", "1,1,0"),
    67: ("Celular", "0,1,1"),
}

TOPIC_DETECTED_CLASS = "/detected_class"
TOPIC_SCAN_ENABLE = "/scan_enable"
TOPIC_LEDS_CMD = "/class_leds"
TOPIC_RGB_CMD = "/rgb_state"


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")

        self.declare_parameter("startup_delay_sec", 15.0)
        self.declare_parameter("scan_timeout_sec", 20.0)
        self.declare_parameter("led_hold_sec", 3.0)
        self.declare_parameter("required_consecutive_detections", 2)
        self.declare_parameter("total_cycles", 3)

        self.startup_delay_sec = float(self.get_parameter("startup_delay_sec").value)
        self.scan_timeout_sec = float(self.get_parameter("scan_timeout_sec").value)
        self.led_hold_sec = float(self.get_parameter("led_hold_sec").value)
        self.required_consecutive = int(
            self.get_parameter("required_consecutive_detections").value
        )
        self.total_cycles = int(self.get_parameter("total_cycles").value)

        self.move_pub = self.create_publisher(String, "/move_cmd", 10)
        self.scan_pub = self.create_publisher(Bool, TOPIC_SCAN_ENABLE, 10)
        self.leds_pub = self.create_publisher(String, TOPIC_LEDS_CMD, 10)
        self.rgb_pub = self.create_publisher(String, TOPIC_RGB_CMD, 10)

        self.create_subscription(Bool, "/move_done", self.on_move_done, 10)
        self.create_subscription(Int32, TOPIC_DETECTED_CLASS, self.on_detection, 10)

        self.state = "STARTUP"
        self.cycle = 1
        self.pending_move = None
        self.move_stage = 0

        self.start_time_s = self._now_s()
        self.scan_start_s = 0.0
        self.led_hold_start_s = 0.0

        self.last_class = None
        self.consecutive_count = 0

        self._set_scan(False)
        self._set_leds("0,0,0")
        self._set_rgb("IDLE")

        self.create_timer(0.1, self.tick)

        self.get_logger().info(
            f"Pausa inicial: {self.startup_delay_sec}s, "
            f"ciclos: {self.total_cycles}."
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _set_scan(self, enabled: bool):
        self.scan_pub.publish(Bool(data=enabled))

    def _set_leds(self, pattern: str):
        self.leds_pub.publish(String(data=pattern))

    def _set_rgb(self, estado: str):
        self.rgb_pub.publish(String(data=estado))

    def _send_move(self, cmd: str):
        self.state = "MOVING"
        self.pending_move = cmd
        self._set_rgb("MOVE")
        self.move_pub.publish(String(data=cmd))
        self.get_logger().info(
            f"[Ciclo {self.cycle}/{self.total_cycles}] "
            f"Enviado /move_cmd='{cmd}', esperando /move_done..."
        )

    def _enter_scan(self):
        self.state = "SCAN"
        self.scan_start_s = self._now_s()
        self.last_class = None
        self.consecutive_count = 0
        self._set_leds("0,0,0")
        self._set_rgb("SCAN")
        self._set_scan(True)
        self.get_logger().info(
            f"[Ciclo {self.cycle}/{self.total_cycles}] "
            f"Entrando a estacion SCAN (timeout={self.scan_timeout_sec:.1f}s)"
        )

    def tick(self):
        now_s = self._now_s()

        if self.state == "STARTUP":
            if now_s - self.start_time_s >= self.startup_delay_sec:
                self.move_stage = 0
                self._send_move("FWD")

        elif self.state == "SCAN":
            if now_s - self.scan_start_s >= self.scan_timeout_sec:
                self.state = "SCAN_ERR"
                self._set_leds("0,0,0")
                self._set_rgb("ERR")
                self.get_logger().error(
                    f"[Ciclo {self.cycle}/{self.total_cycles}] "
                    f"Sin deteccion valida tras {self.scan_timeout_sec:.1f}s -> "
                    f"RGB=ERR (detenido esperando objeto valido...)"
                )

        elif self.state == "LED_HOLD":
            if now_s - self.led_hold_start_s >= self.led_hold_sec:
                self._set_leds("0,0,0")
                self.move_stage = 3
                self._send_move("REV")

    def on_move_done(self, msg: Bool):
        if not msg.data or self.state != "MOVING":
            return

        done_cmd = self.pending_move
        self.pending_move = None
        self.get_logger().info(
            f"[Ciclo {self.cycle}/{self.total_cycles}] "
            f"/move_done recibido para '{done_cmd}'."
        )

        if self.move_stage == 0:
            self.move_stage = 1
            self._send_move("LEFT")
        elif self.move_stage == 1:
            self.move_stage = 2
            self._send_move("FWD")
        elif self.move_stage == 2:
            self._enter_scan()
        elif self.move_stage == 3:
            self.move_stage = 4
            self._send_move("RIGHT")
        elif self.move_stage == 4:
            if self.cycle < self.total_cycles:
                self.cycle += 1
                self.move_stage = 0
                self._send_move("FWD")
            else:
                self.state = "DONE"
                self._set_scan(False)
                self._set_leds("0,0,0")
                self._set_rgb("DONE")
                self.move_pub.publish(String(data="STOP"))
                self.get_logger().info(
                    "Mision completada (3/3 ciclos). Robot detenido."
                )

    def on_detection(self, msg: Int32):
        if self.state not in ("SCAN", "SCAN_ERR"):
            return

        cls_id = int(msg.data)
        if cls_id not in CLASS_TO_LEDS:
            self.last_class = None
            self.consecutive_count = 0
            return

        if cls_id == self.last_class:
            self.consecutive_count += 1
        else:
            self.last_class = cls_id
            self.consecutive_count = 1

        nombre, patron_leds = CLASS_TO_LEDS[cls_id]
        self.get_logger().info(
            f"Deteccion -> clase {cls_id} ({nombre}) "
            f"[{self.consecutive_count}/{self.required_consecutive}]"
        )

        if self.consecutive_count >= self.required_consecutive:
            if self.state == "SCAN_ERR":
                self.get_logger().info("Recuperado de ERR tras deteccion valida.")
            self._set_scan(False)
            self._set_rgb("SCAN")
            self._set_leds(patron_leds)
            self.state = "LED_HOLD"
            self.led_hold_start_s = self._now_s()
            self.get_logger().info(
                f"Clase confirmada: {cls_id} ({nombre}) -> "
                f"LEDS={patron_leds} durante {self.led_hold_sec:.1f}s"
            )


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._set_scan(False)
        node._set_leds("0,0,0")
        node._set_rgb("IDLE")
        node.move_pub.publish(String(data="STOP"))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
