#!/usr/bin/env python3
"""Prueba del ACOPLE FINO con el tag (pit del reto, seccion 7).

Con camara_apriltag.py corriendo, el carrito se acerca al tag corrigiendo su
direccion con la camara y se detiene en la cruz del dock. Luego verifica la
tolerancia del reto (<= 4 cm y <= 6 deg); si no la cumple, retrocede y reintenta
(maximo 2 reintentos). Termina en OK o FALLA.

    python3 scripts/granprix/acople_tag.py
Ctrl+C frena el carrito. Escribe csv/acople_<fecha>.csv.
"""
import csv
import math
import os
import time

TOL_POS = 0.04      # m, reto
TOL_ANG = 6.0       # deg, reto
D_TAG = 0.40        # m, del tag a la cruz del dock (z_dock 0.28 + c_f 0.12)
FOV_UTIL = math.radians(30)   # mantiene el tag a menos de 30 deg del centro (la camara ve +-41)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Acople:
    """Maquina de estados ESPERA -> ACERCAR -> VERIFICAR -> (RETROCEDER -> ACERCAR) -> OK | FALLA."""

    def __init__(self, v_max=0.10, v_min=0.03, k_y=3.0, k_th=1.5, w_max=0.4, reintentos=2):
        self.v_max, self.v_min, self.k_y, self.k_th, self.w_max = v_max, v_min, k_y, k_th, w_max
        self.reintentos_max = reintentos
        self.estado, self.motivo = 'ESPERA', ''
        self.reintentos = 0
        self.t_estado = None
        self.ultima = None          # (t, dx, dy, dth)
        self.verif = []
        self.antes = self.despues = None

    def _cambiar(self, estado, t):
        self.estado, self.t_estado = estado, t

    def paso(self, t, medida):
        """medida = (dx, dy, dth_deg) recien llegada o None. Devuelve (v, w)."""
        if self.t_estado is None:
            self.t_estado = t
        if medida is not None:
            self.ultima = (t,) + tuple(medida)
            if self.antes is None:
                self.antes = tuple(medida)
        edad = t - self.ultima[0] if self.ultima else 1e9
        dt_estado = t - self.t_estado

        if self.estado == 'ESPERA':
            if self.ultima and edad < 0.4:
                self._cambiar('ACERCAR', t)
            elif dt_estado > 5.0:
                self.estado, self.motivo = 'FALLA', 'no se ve el tag'
            return 0.0, 0.0

        if self.estado == 'ACERCAR':
            if edad > 5.0:
                self.estado, self.motivo = 'FALLA', 'tag perdido mas de 5 s'
                return 0.0, 0.0
            if dt_estado > 40.0:
                self.estado, self.motivo = 'FALLA', 'acercamiento excedio 40 s'
                return 0.0, 0.0
            _, dx, dy, dth = self.ultima
            # direccion del tag vista desde el carrito (0 = al centro de la imagen)
            rumbo_tag = math.atan2(-dy, D_TAG - dx)
            if edad > 0.4:
                b = rumbo_tag - math.radians(dth)
                if abs(b) > math.radians(20):
                    # el tag quedo a un costado: girar en el sitio hacia donde se vio por ultima vez
                    return 0.0, clamp(1.0 * b, -0.3, 0.3)
                if -dx > 0.30:
                    # el tag estaba al frente pero lejos (se ve chico y a ratos): seguir avanzando despacio
                    return 0.05, 0.0
                return 0.0, 0.0
            falta = -dx                   # m que faltan para llegar a la cruz
            if falta <= 0.005:
                self.verif = []
                self._cambiar('VERIFICAR', t)
                return 0.0, 0.0
            v = clamp(0.5 * falta, self.v_min, self.v_max)
            # apunta a recuperar el lateral en ~la distancia que falta (minimo 0.30 m): de lejos
            # corrige suave (antes k_y=3 fijo: 9 cm a 1 m => giro de 15 deg y zigzag); de cerca
            # queda igual que antes (1/0.30 = 3.3).
            th_des = 0.0 if falta < 0.06 else clamp(-math.atan2(dy, max(falta, 0.30)), -0.45, 0.45)
            # sin perder el tag de vista: el rumbo deseado no puede alejarlo mas de 30 deg del centro
            th_des = clamp(th_des, rumbo_tag - FOV_UTIL, rumbo_tag + FOV_UTIL)
            w = clamp(self.k_th * (th_des - math.radians(dth)), -self.w_max, self.w_max)
            return v, w

        if self.estado == 'VERIFICAR':
            if dt_estado > 0.5 and medida is not None:     # deja asentar 0.5 s y promedia
                self.verif.append(medida)
            # 01/12: a veces la camara no entrega medidas por ~1 s justo al frenar (la camara si
            # veia el tag despues). Se espera hasta 3 s por 3 medidas; si no llegan, se reintenta.
            if len(self.verif) >= 10 or (dt_estado > 1.5 and len(self.verif) >= 3) or dt_estado > 3.0:
                if len(self.verif) < 3:
                    if self.reintentos < self.reintentos_max:
                        self.reintentos += 1
                        self._cambiar('RETROCEDER', t)
                    else:
                        self.estado, self.motivo = 'FALLA', 'no se ve el tag al verificar'
                    return 0.0, 0.0
                n = len(self.verif)
                dx = sum(m[0] for m in self.verif) / n
                dy = sum(m[1] for m in self.verif) / n
                dth = sum(m[2] for m in self.verif) / n
                self.despues = (dx, dy, dth)
                if math.hypot(dx, dy) <= TOL_POS and abs(dth) <= TOL_ANG:
                    self.estado = 'OK'
                elif self.reintentos < self.reintentos_max:
                    self.reintentos += 1
                    self._cambiar('RETROCEDER', t)
                else:
                    self.estado, self.motivo = 'FALLA', 'fuera de tolerancia tras 2 reintentos'
            return 0.0, 0.0

        if self.estado == 'RETROCEDER':
            if dt_estado < 4.0:
                return -0.06, 0.0         # ~24 cm hacia atras
            self._cambiar('ACERCAR', t)
            return 0.0, 0.0

        return 0.0, 0.0                   # OK o FALLA


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float32MultiArray

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('acople_tag')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    ac = Acople()
    os.makedirs('csv', exist_ok=True)
    ruta = time.strftime('csv/acople_%Y%m%d_%H%M%S.csv')
    f = open(ruta, 'w', newline='')
    w_csv = csv.writer(f)
    w_csv.writerow(['t', 'estado', 'dx', 'dy', 'dth', 'v', 'w', 'reintentos'])
    nueva = {'m': None}
    cmd = {'v': 0.0, 'w': 0.0}
    t0 = time.monotonic()

    def on_tag(msg):
        _, dx, dy, dth, _, _ = msg.data
        nueva['m'] = (dx, dy, dth)

    def loop():
        t = time.monotonic() - t0
        m, nueva['m'] = nueva['m'], None
        v, w = ac.paso(t, m)
        cmd['v'], cmd['w'] = v, w
        tw = Twist()
        tw.linear.x, tw.angular.z = float(v), float(w)
        pub.publish(tw)
        if m is not None or ac.estado in ('OK', 'FALLA'):
            w_csv.writerow([f'{t:.3f}', ac.estado] + ([f'{x:.4f}' for x in m] if m else ['', '', ''])
                           + [f'{v:.3f}', f'{w:.3f}', ac.reintentos])

    node.create_subscription(Float32MultiArray, '/tag/dock', on_tag, 10)
    node.create_timer(0.05, loop)
    print(f'Acople: esperando el tag... (CSV {ruta})', flush=True)
    estado_previo = None
    try:
        while rclpy.ok() and ac.estado not in ('OK', 'FALLA'):
            rclpy.spin_once(node, timeout_sec=0.05)
            if ac.estado != estado_previo:
                print('  ->', ac.estado, flush=True)
                estado_previo = ac.estado
    except KeyboardInterrupt:
        ac.estado, ac.motivo = 'FALLA', 'Ctrl+C'
    finally:
        for _ in range(10):
            pub.publish(Twist())
            time.sleep(0.05)
        f.close()
        fmt = lambda p: 'sin dato' if p is None else f'dx={p[0]*100:+.1f} cm  dy={p[1]*100:+.1f} cm  dth={p[2]:+.1f} deg'
        print(f'\n{ac.estado} {ac.motivo}  (reintentos: {ac.reintentos})')
        print('  ANTES  :', fmt(ac.antes))
        print('  DESPUES:', fmt(ac.despues))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
