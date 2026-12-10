#!/usr/bin/env python3
"""Nodo camara_apriltag: mide la pose del carrito respecto al tag del dock.

    python3 scripts/granprix/camara_apriltag.py --ros-args -p yaw_cam_deg:=0.0

Publica (solo cuando ve un tag):
    /tag/dock   std_msgs/Float32MultiArray  [id, dx, dy, dth_deg, z_cam, t, x_cam]
                pose del CENTRO del carrito en el marco del dock (ver tag_geom.py)
    /tag/pose   geometry_msgs/PoseStamped   pose del tag en el marco de la camara
                (frame_id = "tag_<id>"), como pide la arquitectura del curso
Al arrancar centra la camara con /servo_s1 y /servo_s2 (servo_s1, servo_s2).
Usa config/camara.yaml: la camara SIEMPRE a 640x480.
"""
import math
import os
import sys

import cv2
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray, Int32

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tag_geom import leer_camara, crear_detector, detectar, pose_en_dock  # noqa: E402


class CamaraApriltag(Node):
    def __init__(self):
        super().__init__('camara_apriltag')
        p = self.declare_parameters('', [
            ('calib', 'config/camara.yaml'), ('camara', 0), ('tamano_mm', 60.0),
            # 01/12 (carrito centrado y recto en la cruz, +-0.5 cm): media 13 lecturas dx=+1.5 cm,
            # dth=-5.0 deg, x_cam=0 => camara 13.4 cm delante del centro (no 12) y mirando recto
            # (yaw 0.5, no 5.5). z_dock + c_f = 0.40 m (tag a 40 cm de la cruz). Servo s2 = -55 (con el que se probo).
            ('c_f', 0.134), ('z_dock', 0.266), ('fps', 15.0), ('yaw_cam_deg', 0.5),
            ('servo_s1', -42), ('servo_s2', -55),
        ])
        gp = lambda n: self.get_parameter(n).value
        self.K, self.dist, self.ancho, self.alto = leer_camara(gp('calib'))
        self.det = crear_detector()
        self.lado = float(gp('tamano_mm')) / 1000.0
        self.c_f, self.z_dock = float(gp('c_f')), float(gp('z_dock'))
        self.yaw_cam = float(gp('yaw_cam_deg'))
        self.cap = cv2.VideoCapture(int(gp('camara')), cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.ancho)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.alto)
        if not self.cap.isOpened():
            raise SystemExit('No se pudo abrir la camara')
        self.pub_dock = self.create_publisher(Float32MultiArray, '/tag/dock', 10)
        self.pub_pose = self.create_publisher(PoseStamped, '/tag/pose', 10)
        s1 = self.create_publisher(Int32, '/servo_s1', 10)
        s2 = self.create_publisher(Int32, '/servo_s2', 10)
        self.servos = (s1, s2, int(gp('servo_s1')), int(gp('servo_s2')))
        self.n_servo = 0
        self.n, self.n_vistos = 0, 0
        self.create_timer(1.0 / float(gp('fps')), self.loop)
        self.create_timer(5.0, self.informe)
        self.get_logger().info(f'camara_apriltag: tag {gp("tamano_mm")} mm, c_f={self.c_f} z_dock={self.z_dock} '
                               f'yaw_cam={self.yaw_cam} deg, servos {gp("servo_s1")}/{gp("servo_s2")}')

    def loop(self):
        self.n_servo += 1
        if self.n_servo % 15 == 1:   # ~1 vez por segundo: la camara vuelve a su lugar aunque el ESP32 tarde o se reinicie
            s1, s2, v1, v2 = self.servos
            s1.publish(Int32(data=v1))
            s2.publish(Int32(data=v2))
        ok, frame = self.cap.read()
        if not ok:
            return
        self.n += 1
        if frame.shape[1] != self.ancho or frame.shape[0] != self.alto:
            self.get_logger().error('La resolucion no coincide con la calibracion')
            return
        medidas = detectar(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), self.det, self.K, self.dist, self.lado)
        if not medidas:
            return
        self.n_vistos += 1
        now = self.get_clock().now()
        # 07/12: se publican TODOS los tags vistos (el mas cercano al final). Antes solo el mas
        # cercano: si otro tag (de otra pista) quedaba mas cerca, el del dock nunca llegaba.
        # tramo.py se queda solo con el ID de su dock.
        for i, rvec, tvec, _ in sorted(medidas, key=lambda m: -float(m[2].reshape(3)[2])):
            dx, dy, dth, z = pose_en_dock(rvec, tvec, self.c_f, self.z_dock, self.yaw_cam)
            x_cam = float(tvec.reshape(3)[0])   # tag a la derecha (+) de la camara [m]: preciso aun lejos
            self.pub_dock.publish(Float32MultiArray(data=[float(i), dx, dy, dth, z, now.nanoseconds * 1e-9, x_cam]))
        R, _ = cv2.Rodrigues(rvec)
        qw = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
        ps = PoseStamped()
        ps.header.stamp = now.to_msg()
        ps.header.frame_id = f'tag_{i}'
        t = tvec.reshape(3)
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(t[0]), float(t[1]), float(t[2])
        if qw > 1e-6:
            ps.pose.orientation.w = qw
            ps.pose.orientation.x = (R[2, 1] - R[1, 2]) / (4 * qw)
            ps.pose.orientation.y = (R[0, 2] - R[2, 0]) / (4 * qw)
            ps.pose.orientation.z = (R[1, 0] - R[0, 1]) / (4 * qw)
        self.pub_pose.publish(ps)

    def informe(self):
        self.get_logger().info(f'{self.n / 5.0:.1f} cuadros/s, tag visto en {self.n_vistos}')
        self.n, self.n_vistos = 0, 0


def main():
    rclpy.init()
    node = CamaraApriltag()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cap.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
