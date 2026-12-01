#!/usr/bin/env python3
"""Prueba de TRAMOS: acople en un dock, giro, recta y acople en el dock siguiente.

Circuito del reto (antihorario): desde cada dock, el siguiente esta 2,0 m a la
IZQUIERDA del carrito (D1 -> D2 -> D3 -> D4 -> D1). El tag del dock n tiene ID n.

    python3 scripts/granprix/tramo.py --ros-args -p dock_inicial:=1 -p tramos:=1

Necesita corriendo: bringup (odometria hibrida) y camara_apriltag.py.
Por cada dock imprime el error ANTES y DESPUES del acople, y el giro y la
distancia planificados. Ctrl+C frena. CSV en csv/tramo_<fecha>.csv.
"""
import csv
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from acople_tag import Acople  # noqa: E402


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def norm(a):
    return math.atan2(math.sin(a), math.cos(a))


class Tramos:
    """ACOPLE -> GIRO -> RECTA -> ACOPLE (siguiente dock) ... -> FIN | FALLA."""

    def __init__(self, dock_inicial=1, tramos=1, lado=2.0, v=0.10, w_giro=0.35, w_lento=0.15,
                 freno_giro=math.radians(4.5), acel=0.4, dist_acople=1.0, cd=1.0, ca=1.0):
        self.dock, self.restantes = dock_inicial, tramos
        self.lado, self.v, self.w_giro, self.w_lento = lado, v, w_giro, w_lento
        self.freno, self.acel, self.dist_acople = freno_giro, acel, dist_acople
        self.cd, self.ca = cd, ca                    # escalas de distancia y de giro (recalibracion)
        self.estado, self.motivo = 'ACOPLE', ''
        self.acople = Acople()
        self.t_estado = 0.0
        self.w_cmd = 0.0
        self.registro = []                           # resumen por dock
        self.yaw_ref = self.L = self.phi = None
        self.x0 = self.y0 = None
        self.chk = None                              # (t, yaw) para detectar giro sin avance

    def _ir(self, estado, t):
        self.estado, self.t_estado = estado, t

    def paso(self, t, odom, medida):
        """odom = (x, y, yaw) o None; medida = (id, dx, dy, dth_deg) nueva o None. Devuelve (v, w)."""
        tag = None
        if medida is not None and int(medida[0]) == self.dock:
            tag = tuple(medida[1:])

        if self.estado == 'ACOPLE':
            v, w = self.acople.paso(t, tag)
            if self.acople.estado == 'OK':
                self.registro.append(dict(dock=self.dock, antes=self.acople.antes,
                                          despues=self.acople.despues, reintentos=self.acople.reintentos))
                if self.restantes == 0 or odom is None:
                    self.estado = 'FIN'
                    return 0.0, 0.0
                self._planear(odom, t)
                return 0.0, 0.0
            if self.acople.estado == 'FALLA':
                self.estado, self.motivo = 'FALLA', f'acople en D{self.dock}: {self.acople.motivo}'
            return v, w

        if odom is None:
            return 0.0, 0.0
        x, y, yaw = odom

        if self.estado == 'GIRO':
            falta = norm(self.yaw_ref - yaw)
            # seguridad: si se ordena girar y la odometria no avanza 3 deg en 3 s, parar
            if self.chk is None or t - self.chk[0] >= 3.0:
                if self.chk is not None and abs(self.w_cmd) > 0.1 and abs(norm(yaw - self.chk[1])) < math.radians(3):
                    self.estado, self.motivo = 'FALLA', 'la odometria no registra el giro (revisar /imu y /odom)'
                    return 0.0, 0.0
                self.chk = (t, yaw)
            if abs(falta) <= self.freno:
                self.w_cmd = 0.0
                self.x0, self.y0 = x, y
                self._ir('RECTA', t)
                return 0.0, 0.0
            if t - self.t_estado > 20.0:
                self.estado, self.motivo = 'FALLA', 'giro excedio 20 s'
                return 0.0, 0.0
            deseada = math.copysign(self.w_giro if abs(falta) > math.radians(15) else self.w_lento, falta)
            self.w_cmd += clamp(deseada - self.w_cmd, -self.acel * 0.05, self.acel * 0.05)
            return 0.0, self.w_cmd

        if self.estado == 'RECTA':
            recorrido = math.hypot(x - self.x0, y - self.y0)
            if tag is not None and -tag[0] < self.dist_acople:
                self.acople = Acople()                 # el tag del dock siguiente ya se ve (< 1,0 m)
                self.acople.paso(t, tag)
                self._ir('ACOPLE', t)
                return 0.0, 0.0
            if recorrido > self.L / self.cd + 0.15:
                self.estado, self.motivo = 'FALLA', f'recorrio {recorrido:.2f} m sin ver el tag {self.dock}'
                return 0.0, 0.0
            w = clamp(1.5 * norm(self.yaw_ref - yaw), -0.3, 0.3)    # mantiene el rumbo planificado
            return self.v, w

        return 0.0, 0.0

    def _planear(self, odom, t):
        """Desde la pose medida en el dock actual hacia la cruz del siguiente (2 m a la izquierda)."""
        dx, dy, dth = self.acople.despues
        th = math.radians(dth)
        ex, ey = 0.0 - dx, self.lado - dy           # vector a la cruz siguiente, en el marco del dock
        self.phi = norm(math.atan2(ey, ex) - th)
        self.L = math.hypot(ex, ey)
        self.yaw_ref = norm(odom[2] + self.phi / self.ca)
        self.registro[-1].update(phi=math.degrees(self.phi), L=self.L)
        self.dock = self.dock % 4 + 1
        self.restantes -= 1
        self.w_cmd = 0.0
        self.chk = None
        self._ir('GIRO', t)


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float32MultiArray

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('tramo')
    node.declare_parameter('dock_inicial', 1)
    node.declare_parameter('tramos', 1)
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    tr = Tramos(int(node.get_parameter('dock_inicial').value), int(node.get_parameter('tramos').value))
    os.makedirs('csv', exist_ok=True)
    ruta = time.strftime('csv/tramo_%Y%m%d_%H%M%S.csv')
    f = open(ruta, 'w', newline='')
    out = csv.writer(f)
    out.writerow(['t', 'estado', 'dock', 'x', 'y', 'yaw', 'tag_id', 'dx', 'dy', 'dth', 'v', 'w'])
    st = {'odom': None, 'tag': None, 'odom_t': -1e9}
    t0 = time.monotonic()

    def on_odom(m):
        p = m.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st['odom'] = (p.position.x, p.position.y, yaw)
        st['odom_t'] = time.monotonic() - t0

    def on_tag(m):
        st['tag'] = tuple(m.data[:4])

    def loop():
        t = time.monotonic() - t0
        tag, st['tag'] = st['tag'], None
        odom = st['odom'] if t - st['odom_t'] < 0.5 else None   # sin /odom reciente => quieto
        v, w = tr.paso(t, odom, tag)
        tw = Twist()
        tw.linear.x, tw.angular.z = float(v), float(w)
        pub.publish(tw)
        o = st['odom'] or (float('nan'),) * 3
        out.writerow([f'{t:.3f}', tr.estado, tr.dock] + [f'{x:.4f}' for x in o]
                     + ([f'{x:.4f}' for x in tag] if tag else ['', '', '', '']) + [f'{v:.3f}', f'{w:.3f}'])

    node.create_subscription(Odometry, '/odom', on_odom, 10)
    node.create_subscription(Float32MultiArray, '/tag/dock', on_tag, 10)
    node.create_timer(0.05, loop)
    print(f'Tramos desde D{tr.dock}: {tr.restantes} tramo(s). CSV {ruta}', flush=True)
    previo = None
    try:
        while rclpy.ok() and tr.estado not in ('FIN', 'FALLA'):
            rclpy.spin_once(node, timeout_sec=0.05)
            if (tr.estado, tr.dock) != previo:
                extra = f'  giro {math.degrees(tr.phi):+.1f} deg, recta {tr.L:.2f} m' if tr.estado == 'GIRO' else ''
                print(f'  -> {tr.estado} (D{tr.dock}){extra}', flush=True)
                previo = (tr.estado, tr.dock)
    except KeyboardInterrupt:
        tr.estado, tr.motivo = 'FALLA', 'Ctrl+C'
    finally:
        for _ in range(10):
            pub.publish(Twist())
            time.sleep(0.05)
        f.close()
        fmt = lambda p: 'sin dato' if p is None else f'dx={p[0]*100:+.1f} dy={p[1]*100:+.1f} cm dth={p[2]:+.1f} deg'
        print(f'\n{tr.estado} {tr.motivo}')
        for r in tr.registro:
            print(f"  D{r['dock']}: ANTES {fmt(r['antes'])} | DESPUES {fmt(r['despues'])} | reintentos {r['reintentos']}"
                  + (f" | giro {r['phi']:+.1f} deg, recta {r['L']:.2f} m" if 'phi' in r else ''))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
