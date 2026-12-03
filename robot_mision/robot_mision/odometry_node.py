import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Int32MultiArray, String


class OdometryNode(Node):
    """Calcula /odom oficial y ejecuta el control de maniobras (FWD, REV, LEFT, RIGHT)."""

    def __init__(self):
        super().__init__('odometry_node')

        # Parametros fisicos oficiales del informe
        self.declare_parameter('wheel_radius', 0.0325)
        self.declare_parameter('wheel_base', 0.16858)
        self.declare_parameter('ticks_per_rev', 422.4)  # en el codigo de Pico estaba como 408.3
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('child_frame_id', 'base_link')

        # Parametros de maniobra y control proporcional
        self.declare_parameter('target_distance_m', 1.00)  # ~2069 cuentas; en el codigo de Pico estaba como META = 2000
        self.declare_parameter('target_angle_deg', 90.0)   # ~274 cuentas/rueda con N = 422.4
        self.declare_parameter('kp', 0.2)
        self.declare_parameter('base_pwm', 50.0)
        self.declare_parameter('turn_pwm', 40.0)
        self.declare_parameter('maneuver_timeout_s', 8.0)
        self.declare_parameter('settle_time_s', 0.5)  # en el codigo de Pico estaba como sleep(1.5)

        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_base = float(self.get_parameter('wheel_base').value)
        self.ticks_per_rev = float(self.get_parameter('ticks_per_rev').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.child_frame_id = str(self.get_parameter('child_frame_id').value)

        self.target_distance_m = float(self.get_parameter('target_distance_m').value)
        self.target_angle_rad = math.radians(float(self.get_parameter('target_angle_deg').value))
        self.kp = float(self.get_parameter('kp').value)
        self.base_pwm = float(self.get_parameter('base_pwm').value)
        self.turn_pwm = float(self.get_parameter('turn_pwm').value)
        self.maneuver_timeout_s = float(self.get_parameter('maneuver_timeout_s').value)
        self.settle_time_s = float(self.get_parameter('settle_time_s').value)

        self.meters_per_tick = (2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev

        # Estado de odometria global
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.curr_left = 0
        self.curr_right = 0
        self.prev_left = None
        self.prev_right = None
        self.prev_time = None

        # Estado de la maniobra actual
        self.active_cmd = None
        self.settling = False
        self.settle_start_s = 0.0
        self.maneuver_start_s = 0.0
        self.maneuver_dist = 0.0
        self.maneuver_angle = 0.0
        self.start_left = 0
        self.start_right = 0

        # Publicadores
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.pwm_pub = self.create_publisher(String, '/motor_pwm', 10)
        self.done_pub = self.create_publisher(Bool, '/move_done', 10)

        # Suscripciones
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self.on_ticks, 10)
        self.create_subscription(String, '/move_cmd', self.on_move_cmd, 10)

        # Lazo de control a 50 Hz (0.02 s); en el codigo de Pico estaba como sleep(0.01)
        self.create_timer(0.02, self.control_loop)

        self.get_logger().info(
            f'OdometryNode + Control activo (r={self.wheel_radius} m, '
            f'b={self.wheel_base} m, N={self.ticks_per_rev})'
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _send_pwm(self, left: float, right: float):
        left_i = int(max(-100.0, min(100.0, round(left))))
        right_i = int(max(-100.0, min(100.0, round(right))))
        self.pwm_pub.publish(String(data=f'{left_i},{right_i}'))

    def on_move_cmd(self, msg: String):
        cmd = msg.data.strip().upper()
        if cmd == 'STOP':
            self.active_cmd = None
            self.settling = False
            self._send_pwm(0.0, 0.0)
            self.get_logger().info('Maniobra detenida (STOP)')
            return

        if cmd not in ('FWD', 'REV', 'LEFT', 'RIGHT'):
            self.get_logger().warn(f'Comando /move_cmd invalido: "{cmd}"')
            return

        self.active_cmd = cmd
        self.settling = False
        self.maneuver_start_s = self._now_s()
        self.maneuver_dist = 0.0
        self.maneuver_angle = 0.0
        self.start_left = self.curr_left
        self.start_right = self.curr_right
        self.get_logger().info(f'Iniciando maniobra: {cmd}')

    def on_ticks(self, msg: Int32MultiArray):
        if len(msg.data) < 2:
            return

        left_ticks = int(msg.data[0])
        right_ticks = int(msg.data[1])
        now = self.get_clock().now()

        self.curr_left = left_ticks
        self.curr_right = right_ticks

        if self.prev_left is None:
            self.prev_left = left_ticks
            self.prev_right = right_ticks
            self.prev_time = now
            self.publish_odom(now, 0.0, 0.0)
            return

        d_left = left_ticks - self.prev_left
        d_right = right_ticks - self.prev_right
        dt = (now - self.prev_time).nanoseconds / 1e9

        ds_l = d_left * self.meters_per_tick
        ds_r = d_right * self.meters_per_tick
        ds = 0.5 * (ds_l + ds_r)
        dtheta = (ds_r - ds_l) / self.wheel_base

        # Integracion por punto medio
        theta_mid = self.theta + 0.5 * dtheta
        self.x += ds * math.cos(theta_mid)
        self.y += ds * math.sin(theta_mid)
        self.theta = math.atan2(
            math.sin(self.theta + dtheta),
            math.cos(self.theta + dtheta),
        )

        # Acumuladores de la maniobra en curso
        if self.active_cmd is not None and not self.settling:
            self.maneuver_dist += ds
            self.maneuver_angle += dtheta

        vx = ds / dt if dt > 1e-6 else 0.0
        wz = dtheta / dt if dt > 1e-6 else 0.0
        self.publish_odom(now, vx, wz)

        self.prev_left = left_ticks
        self.prev_right = right_ticks
        self.prev_time = now

    def control_loop(self):
        if self.active_cmd is None:
            return

        now_s = self._now_s()

        # Pausa breve tras frenar para que el chasis termine de asentarse
        if self.settling:
            self._send_pwm(0.0, 0.0)
            if now_s - self.settle_start_s >= self.settle_time_s:
                done_cmd = self.active_cmd
                self.active_cmd = None
                self.settling = False
                self.get_logger().info(f'Maniobra {done_cmd} completada -> /move_done=True')
                self.done_pub.publish(Bool(data=True))
            return

        # Proteccion por timeout igual que en el codigo de prueba
        if now_s - self.maneuver_start_s > self.maneuver_timeout_s:
            self.get_logger().error(
                f'TIMEOUT en {self.active_cmd}: revisa encoders o motores'
            )
            self.active_cmd = None
            self._send_pwm(0.0, 0.0)
            return

        # Avance relativo en cuentas para el lazo proporcional (misma logica que pico2_1m.py)
        av_izq = self.curr_left - self.start_left
        av_der = self.curr_right - self.start_right

        if self.active_cmd == 'FWD':
            if self.maneuver_dist >= self.target_distance_m:
                self._enter_settle()
                return
            error = av_izq - av_der
            pwm_l = max(0.0, min(100.0, self.base_pwm - self.kp * error))
            pwm_r = max(0.0, min(100.0, self.base_pwm + self.kp * error))
            self._send_pwm(pwm_l, pwm_r)

        elif self.active_cmd == 'REV':
            if self.maneuver_dist <= -self.target_distance_m:
                self._enter_settle()
                return
            error = (-av_izq) - (-av_der)
            pwm_l = -max(0.0, min(100.0, self.base_pwm - self.kp * error))
            pwm_r = -max(0.0, min(100.0, self.base_pwm + self.kp * error))
            self._send_pwm(pwm_l, pwm_r)

        elif self.active_cmd == 'LEFT':
            if self.maneuver_angle >= self.target_angle_rad:
                self._enter_settle()
                return
            error = (-av_izq) - av_der
            pwm_l = -max(0.0, min(100.0, self.turn_pwm - self.kp * error))
            pwm_r = max(0.0, min(100.0, self.turn_pwm + self.kp * error))
            self._send_pwm(pwm_l, pwm_r)

        elif self.active_cmd == 'RIGHT':
            if self.maneuver_angle <= -self.target_angle_rad:
                self._enter_settle()
                return
            error = av_izq - (-av_der)
            pwm_l = max(0.0, min(100.0, self.turn_pwm - self.kp * error))
            pwm_r = -max(0.0, min(100.0, self.turn_pwm + self.kp * error))
            self._send_pwm(pwm_l, pwm_r)

    def _enter_settle(self):
        self._send_pwm(0.0, 0.0)
        self.settling = True
        self.settle_start_s = self._now_s()

    def publish_odom(self, stamp, vx: float, wz: float):
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = self.child_frame_id

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = math.sin(self.theta * 0.5)
        odom.pose.pose.orientation.w = math.cos(self.theta * 0.5)

        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz

        self.odom_pub.publish(odom)


def main():
    rclpy.init()
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._send_pwm(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()