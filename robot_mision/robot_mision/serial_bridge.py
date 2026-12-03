import serial
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, String


VALID_RGB = {'IDLE', 'MOVE', 'SCAN', 'ERR', 'DONE'}
VALID_LEDS = {'1,0,0', '0,1,0', '0,0,1', '1,1,0', '0,1,1', '0,0,0'}


class SerialBridge(Node):
    """Unico dueno del puerto serial hacia la Raspberry Pi Pico."""

    def __init__(self):
        super().__init__('serial_bridge')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)

        self.port = str(self.get_parameter('port').value)
        self.baud = int(self.get_parameter('baud').value)

        self.ser = None
        self.buffer = bytearray()
        self.last_attempt = -100.0

        # Publicador (Pico -> ROS 2)
        self.ticks_pub = self.create_publisher(Int32MultiArray, '/wheel_ticks', 10)

        # Suscripciones (ROS 2 -> Pico)
        self.create_subscription(String, '/motor_pwm', self.on_motor_pwm, 10)
        self.create_subscription(String, '/class_leds', self.on_class_leds, 10)
        self.create_subscription(String, '/rgb_state', self.on_rgb_state, 10)

        # Lectura no bloqueante a 50 Hz
        self.create_timer(0.02, self.poll)
        self.get_logger().info(f'SerialBridge listo en {self.port} @ {self.baud}')

    def connect(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_attempt < 2.0:
            return
        self.last_attempt = now
        try:
            self.ser = serial.Serial(
                self.port, self.baud, timeout=0, write_timeout=0.1
            )
            self.buffer.clear()
            self.get_logger().info(f'Pico conectada en {self.port}')
            # Estado seguro al conectar
            self.send_line('PWM,0,0')
            self.send_line('LEDS,0,0,0')
            self.send_line('RGB,IDLE')
        except (serial.SerialException, OSError) as exc:
            self.get_logger().warn(f'No se puede abrir {self.port}: {exc}')
            self.ser = None

    def disconnect(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def send_line(self, line: str):
        if not (self.ser and self.ser.is_open):
            self.get_logger().warn(f'Puerto cerrado; no se envio: {line}')
            return
        try:
            self.ser.write(f'{line}\n'.encode('ascii'))
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f'Error al escribir "{line}": {exc}')
            self.disconnect()

    def on_motor_pwm(self, msg: String):
        parts = msg.data.strip().split(',')
        if len(parts) != 2:
            self.get_logger().warn(f'Comando /motor_pwm invalido: "{msg.data}"')
            return
        try:
            left = int(parts[0])
            right = int(parts[1])
        except ValueError:
            self.get_logger().warn(f'Valores /motor_pwm no numericos: "{msg.data}"')
            return
        self.send_line(f'PWM,{left},{right}')

    def on_class_leds(self, msg: String):
        pattern = msg.data.strip()
        if pattern not in VALID_LEDS:
            self.get_logger().warn(f'Patron /class_leds invalido: "{pattern}"')
            return
        self.send_line(f'LEDS,{pattern}')

    def on_rgb_state(self, msg: String):
        state = msg.data.strip().upper()
        if state not in VALID_RGB:
            self.get_logger().warn(f'Estado /rgb_state invalido: "{state}"')
            return
        self.send_line(f'RGB,{state}')

    def poll(self):
        if self.ser is None:
            self.connect()
            return
        try:
            waiting = self.ser.in_waiting
            if waiting > 0:
                data = self.ser.read(min(waiting, 1024))
                if data:
                    self.buffer.extend(data)
            if len(self.buffer) > 4096:
                self.buffer.clear()
                self.get_logger().warn('Buffer serial reiniciado por exceso de datos')
            for _ in range(30):
                if b'\n' not in self.buffer:
                    break
                raw, _, remaining = self.buffer.partition(b'\n')
                self.buffer = bytearray(remaining)
                line = raw.decode('ascii', errors='ignore').strip()
                if line:
                    self.process(line)
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f'Pico desconectada: {exc}')
            self.disconnect()

    def process(self, line: str):
        if line.startswith('ENC,'):
            fields = line.split(',')
            if len(fields) != 3:
                return
            try:
                left_ticks = int(fields[1])
                right_ticks = int(fields[2])
            except ValueError:
                return
            msg = Int32MultiArray()
            msg.data = [left_ticks, right_ticks]
            self.ticks_pub.publish(msg)

    def destroy_node(self):
        try:
            if self.ser and self.ser.is_open:
                self.ser.write(b'PWM,0,0\nLEDS,0,0,0\nRGB,IDLE\n')
        except Exception:
            pass
        self.disconnect()
        return super().destroy_node()


def main():
    rclpy.init()
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()