#!/usr/bin/env python3
"""Re-escala /odom_raw (firmware, r0 y b0 fijos) con wheel_radius y wheel_separation
del YAML y publica /odom + tf odom->base_footprint.
  ds'  = ds  * r/r0
  dth' = dth * r/r0 * b0/b_eff
D7 (odometria hibrida): mientras el robot GIRA (|dth/dt| de las ruedas > umbral_giro),
el rumbo sale del giroscopio de /imu, porque en los giros las ruedas patinan y los
encoders no ven el giro real (27/11: odom ~90 deg vs real 81-97 deg; giroscopio +-2 deg).
En las rectas se usan las ruedas: el firmware pone en cero los giros muy lentos.
La posicion (x, y) siempre sale de las ruedas. usar_imu_giro:=false vuelve al original.
SESGO (01/12): quieto, el giroscopio marca ~+2.1 deg/s. Cuando las ruedas dicen que el robot
esta quieto se aprende ese valor (promedio movil) y se resta siempre. Sin esto el rumbo de
/odom sumaba ~10 deg de mas en cada giro y en la recta se 'torcia' => el robot se iba a la derecha.
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class OdomCorrector(Node):
    def __init__(self):
        super().__init__('odom_corrector')
        self.declare_parameter('wheel_radius', 0.0325)             # r  [m]
        self.declare_parameter('wheel_separation', 0.24)           # b_eff [m]
        self.declare_parameter('firmware_wheel_radius', 0.0325)    # r0 [m]
        self.declare_parameter('firmware_wheel_separation', 0.24)  # b0 [m]
        self.declare_parameter('input_topic', '/odom_raw')
        self.declare_parameter('output_topic', '/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('usar_imu_giro', True)      # D7: rumbo del giroscopio al girar
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('umbral_giro', 0.05)        # [rad/s] desde aqui "esta girando"
        self.declare_parameter('gyro_scale', 1.013)        # el giroscopio marca ~1.3 % menos (25/11)
        self.declare_parameter('imu_timeout', 0.3)         # [s] IMU mas vieja => usar ruedas
        self.declare_parameter('sesgo_alfa', 0.05)         # rapidez del promedio del sesgo (~2 s quieto)

        self._update_gains()
        self.add_on_set_parameters_callback(self._on_params)

        self.x = 0.0    # pose corregida [m, m, rad]
        self.y = 0.0
        self.th = 0.0
        self.prev = None  # (x, y, yaw) del /odom_raw anterior
        self.prev_stamp = None  # hora (s) del /odom_raw anterior
        self.n_msgs = 0
        # D7: giro acumulado por el giroscopio desde el /odom_raw anterior
        self.gyro_acc = 0.0
        self.gyro_rate = 0.0
        self.imu_stamp = None
        self.imu_rx = None
        self.imu_mono = None    # hora local (monotonic) del /imu anterior
        self.n_imu_used = 0
        self.n_imu_rechazado = 0
        self.ventana = []       # (t, |giro ruedas|, |giro giroscopio|) de los ultimos 2 s
        self.sesgo = 0.0        # rad/s que marca el giroscopio con el robot quieto
        self.gz_suma = 0.0      # suma y cantidad de gz crudos desde el /odom_raw anterior
        self.gz_n = 0
        self.n_sesgo = 0        # actualizaciones del sesgo (para el log)

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.pub = self.create_publisher(Odometry, out_topic, 10)
        self.sub = self.create_subscription(Odometry, in_topic, self._cb, qos_profile_sensor_data)
        self.reset_sub = self.create_subscription(Empty, '/odom_reset', self._reset, 10)
        self.imu_sub = self.create_subscription(
            Imu, self.get_parameter('imu_topic').value, self._imu_cb, qos_profile_sensor_data)
        self.tf_br = TransformBroadcaster(self) if self.get_parameter('publish_tf').value else None
        self.timer = self.create_timer(5.0, self._watchdog)

        self.get_logger().info(
            f'{in_topic} -> {out_topic} | r={self.r:.4f} (r0={self.r0:.4f}) '
            f'b_eff={self.b:.4f} (b0={self.b0:.4f}) k_lin={self.k_lin:.4f} k_ang={self.k_ang:.4f} '
            f'| usar_imu_giro={self.get_parameter("usar_imu_giro").value}')

    def _update_gains(self):
        self.r = float(self.get_parameter('wheel_radius').value)
        self.b = float(self.get_parameter('wheel_separation').value)
        self.r0 = float(self.get_parameter('firmware_wheel_radius').value)
        self.b0 = float(self.get_parameter('firmware_wheel_separation').value)
        self.k_lin = self.r / self.r0                    # factor sobre distancia
        self.k_ang = (self.r / self.r0) * (self.b0 / self.b)  # factor sobre giro

    def _on_params(self, params):
        names = {'wheel_radius': 'r', 'wheel_separation': 'b',
                 'firmware_wheel_radius': 'r0', 'firmware_wheel_separation': 'b0'}
        new = {a: getattr(self, a) for a in names.values()}
        for p in params:
            if p.name in names:
                try:
                    v = float(p.value)
                except (TypeError, ValueError):
                    return SetParametersResult(successful=False, reason='debe ser numero')
                if v <= 0.0:
                    return SetParametersResult(successful=False, reason='debe ser > 0')
                new[names[p.name]] = v
        self.r, self.b, self.r0, self.b0 = new['r'], new['b'], new['r0'], new['b0']
        self.k_lin = self.r / self.r0
        self.k_ang = (self.r / self.r0) * (self.b0 / self.b)
        self.get_logger().info(
            f'r={self.r:.4f} b_eff={self.b:.4f} k_lin={self.k_lin:.4f} k_ang={self.k_ang:.4f}')
        return SetParametersResult(successful=True)

    def _reset(self, _msg):
        self.x = self.y = self.th = 0.0
        self.prev = None
        self.prev_stamp = None
        self.gyro_acc = 0.0
        self.get_logger().info('pose en cero')

    def _imu_cb(self, msg):
        """Integra la velocidad angular z entre mensajes, con la hora del header."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        mono = time.monotonic()
        gz = msg.angular_velocity.z
        if math.isfinite(gz):
            self.gz_suma += gz
            self.gz_n += 1
            gz -= self.sesgo                 # sin el sesgo: quieto => 0
        if self.imu_stamp is not None and math.isfinite(gz):
            dt = stamp - self.imu_stamp
            if not 0.0 < dt <= 0.2:
                # header invalido (p. ej. recien encendido, el ESP32 sin hora): usar la hora de llegada
                dt = mono - self.imu_mono
            if 0.0 < dt <= 0.2:   # descarta huecos
                self.gyro_acc += 0.5 * (self.gyro_rate + gz) * dt   # trapecio
        self.imu_stamp = stamp
        self.imu_mono = mono
        self.gyro_rate = gz if math.isfinite(gz) else 0.0
        self.imu_rx = self.get_clock().now()

    def _imu_fresca(self):
        if self.imu_rx is None:
            return False
        age = (self.get_clock().now() - self.imu_rx).nanoseconds * 1e-9
        return age <= float(self.get_parameter('imu_timeout').value)

    def _watchdog(self):
        if self.n_msgs == 0:
            self.get_logger().warn(
                'sin /odom_raw: revisar docker ps (micro_ros_agent), ROS_DOMAIN_ID=20, '
                'o resetear el ESP32 (sh ~/reset_esp32.sh en la Pi)')
        self.n_msgs = 0
        self.get_logger().info(f'sesgo del giroscopio {math.degrees(self.sesgo):+.2f} deg/s '
                               f'({self.n_sesgo} muestras quieto en 5 s)')
        self.n_sesgo = 0
        if self.n_imu_used:
            self.get_logger().info(f'D7: {self.n_imu_used} pasos con rumbo del giroscopio (ultimos 5 s)')
            self.n_imu_used = 0
        if self.n_imu_rechazado:
            self.get_logger().warn(
                f'D7: {self.n_imu_rechazado} pasos con el giroscopio casi en 0 mientras las ruedas '
                'giraban: se usaron las ruedas (revisar /imu o reiniciar el ESP32)')
            self.n_imu_rechazado = 0

    def _cb(self, msg):
        self.n_msgs += 1
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        pyaw = yaw_from_quat(msg.pose.pose.orientation)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        gyro_dth = self.gyro_acc            # giro del giroscopio desde el mensaje anterior
        self.gyro_acc = 0.0
        gz_medio = self.gz_suma / self.gz_n if self.gz_n else None
        self.gz_suma, self.gz_n = 0.0, 0
        usar_imu = False

        if self.prev is not None:
            x0, y0, yaw0 = self.prev
            dx, dy = px - x0, py - y0
            ds = math.hypot(dx, dy)
            if dx * math.cos(yaw0) + dy * math.sin(yaw0) < 0.0:
                ds = -ds
            dth = wrap(pyaw - yaw0)

            # Sesgo: si las ruedas no se movieron en este paso, lo que marca el giroscopio es sesgo.
            if (gz_medio is not None and abs(ds) < 0.0005 and abs(dth) < 0.001
                    and abs(gz_medio) < 0.08):
                a = float(self.get_parameter('sesgo_alfa').value)
                self.sesgo += a * (gz_medio - self.sesgo)
                self.n_sesgo += 1
            ds *= self.k_lin
            dth *= self.k_ang
            # D7: si las ruedas O el giroscopio dicen que esta girando (incluye la inercia
            # despues de frenar) y hay IMU reciente, el giro real lo da el giroscopio.
            dt = stamp - self.prev_stamp if self.prev_stamp is not None else 0.0
            umbral = float(self.get_parameter('umbral_giro').value)
            if (self.get_parameter('usar_imu_giro').value and 0.0 < dt <= 0.5
                    and max(abs(dth), abs(gyro_dth)) / dt > umbral
                    and self._imu_fresca()):
                # Giroscopio "muerto": en los ultimos 2 s las ruedas giraron > 30 deg y el
                # giroscopio casi nada. NO se decide con un solo paso: en un carrito de 4 ruedas
                # es normal que las ruedas giren sin que el cuerpo gire (rozamiento), y en ese
                # caso el que tiene razon es el giroscopio.
                self.ventana.append((stamp, abs(dth), abs(gyro_dth)))
                self.ventana = [v for v in self.ventana if stamp - v[0] <= 2.0]
                ruedas = sum(v[1] for v in self.ventana)
                giro = sum(v[2] for v in self.ventana)
                if ruedas > math.radians(30) and giro < math.radians(2):
                    self.n_imu_rechazado += 1
                else:
                    dth = gyro_dth * float(self.get_parameter('gyro_scale').value)
                    usar_imu = True
                    self.n_imu_used += 1
            th_mid = self.th + 0.5 * dth
            self.x += ds * math.cos(th_mid)
            self.y += ds * math.sin(th_mid)
            self.th = wrap(self.th + dth)
        self.prev = (px, py, pyaw)
        self.prev_stamp = stamp

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        out.pose.pose.position.x = self.x
        out.pose.pose.position.y = self.y
        out.pose.pose.orientation = quat_from_yaw(self.th)
        out.pose.covariance = msg.pose.covariance
        out.twist.twist.linear.x = msg.twist.twist.linear.x * self.k_lin
        out.twist.twist.linear.y = msg.twist.twist.linear.y * self.k_lin
        out.twist.twist.angular.z = (self.gyro_rate * float(self.get_parameter('gyro_scale').value)
                                     if usar_imu else msg.twist.twist.angular.z * self.k_ang)
        out.twist.covariance = msg.twist.covariance
        self.pub.publish(out)

        if self.tf_br is not None:
            t = TransformStamped()
            t.header = out.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation = out.pose.pose.orientation
            self.tf_br.sendTransform(t)


def main():
    rclpy.init()
    node = OdomCorrector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
