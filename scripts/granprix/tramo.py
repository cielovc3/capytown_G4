#!/usr/bin/env python3
"""Prueba de TRAMOS: acople en un dock, giro, recta y acople en el dock siguiente.

Circuito del reto (antihorario): desde cada dock, el siguiente esta 2,0 m a la
IZQUIERDA del carrito (D1 -> D2 -> D3 -> D4 -> D1). El tag del dock n tiene ID n.

    python3 scripts/granprix/tramo.py --ros-args -p dock_inicial:=1 -p tramos:=1

Necesita corriendo: bringup (odometria hibrida) y camara_apriltag.py.
Por cada dock imprime el error ANTES y DESPUES del acople, y el giro y la
distancia planificados. En cada dock hace el PIT (pit.py): reset de pose,
recalibracion de cd y ca y una fila en csv/pits_<fecha>.csv.
Ctrl+C frena. Todo queda en csv/tanda_<fecha>/ (evidencias.py): tramo.csv, sensores.csv, vueltas.csv,
pits.csv, intervenciones.csv y mensajes.csv. Publica /pit/medicion y /pit/calibracion para el bag.

Con MQTT (-p broker:=IP) obedece los botones del tablero (puente_mqtt.py): E-STOP, reset,
reiniciar_vuelta e iniciar. -p esperar_iniciar:=true: no arranca hasta el botón "iniciar".
La telemetría incluye la batería (V) y el error de odometría del último pit.
"""
import csv
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from acople_tag import Acople  # noqa: E402
from evidencias import Evidencias  # noqa: E402
from pit import Pit  # noqa: E402


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def norm(a):
    return math.atan2(math.sin(a), math.cos(a))


D_TAG = 0.40     # m, del tag a la cruz del dock
C_F = 0.134      # m, de la camara al centro del carrito (medido 01/12)
T_ESPERA_ESTACION = 45.0   # s maximo esperando el resultado de una estacion
YAW_CAM = math.radians(0.5)   # cuanto mira la camara a la IZQUIERDA del eje (igual que camara_apriltag)


def fusionar(dth_tag, z, x_cam, th_odom):
    """Pose en el dock usando el rumbo de la odometria cuando el tag esta lejos.

    Lejos (z > 0.9 m) el angulo del tag es ruidoso (tag chico, ambiguedad de IPPE: el
    carrito "serpentea"), pero la DIRECCION al tag (x_cam, z) sigue siendo precisa.
    Se mezcla: rumbo de la odometria lejos, rumbo del tag cerca (z < 0.5 m).
    Devuelve (dx, dy, dth_deg) del centro del carrito en el marco del dock.
    """
    # 01/12: con el sesgo del giroscopio corregido, el rumbo de la odometria es bueno (+-2 deg):
    # se usa hasta 0.6 m y recien cerca (z <= 0.35 m) manda el angulo del tag.
    wt = clamp((0.6 - z) / 0.25, 0.0, 1.0)
    th = math.radians(wt * dth_tag + (1.0 - wt) * th_odom)
    r = math.hypot(x_cam, z)
    # direccion camara -> tag, en el marco del dock. La camara mira YAW_CAM a la izquierda del
    # carrito: sin sumarlo, a 1.3 m el tag parecia ~12 cm corrido (dy siempre +12..+30 cm al
    # empezar el acople) y el carrito zigzagueaba para "corregir" un error que no existia.
    a = th + YAW_CAM - math.atan2(x_cam, z)
    cx, cy = D_TAG - r * math.cos(a), -r * math.sin(a)
    return cx - C_F * math.cos(th), cy - C_F * math.sin(th), math.degrees(th)


def predecir_pose(pose_m, odom_m, odom):
    """Mueve la ultima pose medida (dx, dy, dth_deg) con lo que se movio la odometria desde
    entonces. Entre fotos (15 fps, y menos al girar: la imagen se mueve) el control ya no usa
    una medida vieja: 01/12 el carrito seguia girando a tope con un rumbo de hace 0.5 s y
    zigzagueaba hasta perder el tag."""
    th_m = math.radians(pose_m[2])
    r = th_m - odom_m[2]
    dxo, dyo = odom[0] - odom_m[0], odom[1] - odom_m[1]
    return (pose_m[0] + math.cos(r) * dxo - math.sin(r) * dyo,
            pose_m[1] + math.sin(r) * dxo + math.cos(r) * dyo,
            math.degrees(th_m + norm(odom[2] - odom_m[2])))


class Tramos:
    """ACOPLE -> GIRO -> RECTA -> ACOPLE (siguiente dock) ... -> FIN | FALLA."""

    def __init__(self, dock_inicial=1, tramos=1, lado=2.0, v=0.10, w_giro=0.35, w_lento=0.15,
                 freno_giro=math.radians(4.5), acel=0.4, dist_acople=1.0, cd=1.0, ca=1.0,
                 giro_extra=math.radians(0.0), pausa_giro=0.0, t_estacion=3.0, pit=None, puente=None):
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
        self.yaw_eje = None          # direccion del eje del dock siguiente, en el marco de /odom
        self.ang_imu = None          # giro acumulado por el giroscopio (rad), lo suma imu()
        self.imu0 = None             # valor de ang_imu al empezar el giro
        self.sesgo = 0.0             # rad/s que marca el giroscopio estando QUIETO (se resta)
        self.muestras_sesgo = None   # lista mientras se mide el sesgo (robot quieto antes de girar)
        self.t_sesgo = 1.5           # s quieto midiendo el sesgo antes de cada giro
        self.phi_obj = 0.0           # giro a hacer (rad), ya corregido por ca
        self.gyro_scale = 1.013      # el giroscopio marca ~1.3 % menos (25/11)
        self.freno_imu = math.radians(1.5)
        self.giro_extra = giro_extra  # grados de mas en cada giro (0: con el sesgo restado ya no hace falta)
        self.pausa_giro = pausa_giro  # s quieto al terminar el giro (para medirlo a mano)
        self.yaw_giro0 = None         # yaw de odometria al empezar el giro
        self.desfase = []            # muestras de (angulo tag - angulo odometria) en el dock siguiente
        self.x0 = self.y0 = None
        self.chk = None                              # (t, yaw) para detectar giro sin avance
        self.pit = pit                               # logica del pit (pit.py): reset, cd/ca, pits.csv
        self.t_estacion = t_estacion                 # s quieto en el dock (estacion simulada)
        self.t_llegada = 0.0                         # cuando empezo el acople de este dock
        self.post = []                               # medidas del tag en el pit (segunda medida)
        self.pose_pit = None                         # pose final medida en el pit (dx, dy, dth)
        self.ult = None                              # (t, pose medida, odom) de la ultima foto con tag
        self.puente = puente                         # PuenteCarro (MQTT) o None = estacion simulada
        self.pieza = None                            # pieza a bordo (la cambia la estacion)
        self.sol = None                              # (t envio, intentos) de la solicitud en curso
        self.vuelta_n = 0                            # vuelta actual (empieza en E1)
        self.vuelta_t0 = None                        # hora (reloj comun) en que empezo la vuelta
        self.aviso = ''                              # ultimo aviso de la estacion
        self.tramos_vuelta = 0                       # tramos hechos desde que se abrio la vuelta en E1
        self.pit_ok = True                           # la estacion respondio ok en este pit
        self.al_llegada = None                       # funcion(dock): acople terminado (evidencia)
        self.al_pit = None                           # funcion(dock, ok, fila de pits.csv): pit cerrado

    def _ir(self, estado, t):
        self.estado, self.t_estado = estado, t

    def paso(self, t, odom, medida):
        """odom = (x, y, yaw) o None; medida = (id, dx, dy, dth_deg) nueva o None. Devuelve (v, w)."""
        tag = None
        if medida is not None and int(medida[0]) == self.dock:
            tag = tuple(medida[1:4])
            if self.yaw_eje is not None and odom is not None and len(medida) >= 6:
                th_odom = math.degrees(norm(odom[2] - self.yaw_eje))
                # El eje del dock puede no estar exactamente a 90 deg del anterior (tag algo girado,
                # deriva lenta en la recta): se estima ese desfase con la MEDIANA de
                # (angulo del tag - angulo de la odometria). La mediana ignora los saltos del tag lejano.
                # Solo con el tag CERCA (z < 0.6 m) su angulo es confiable. Antes se aceptaba hasta
                # 1.3 m y las primeras muestras (ruidosas) movian todo => serpenteo al detectar el tag.
                if medida[4] < 0.6:
                    self.desfase = (self.desfase + [medida[3] - th_odom])[-60:]
                if len(self.desfase) >= 5:
                    th_odom += sorted(self.desfase)[len(self.desfase) // 2]
                tag = fusionar(medida[3], medida[4], medida[5], th_odom)

        if odom is not None and tag is not None:
            self.ult = (t, tag, odom)
        elif (odom is not None and self.ult is not None and t - self.ult[0] < 0.8
              and self.estado == 'ACOPLE' and self.acople.estado == 'ACERCAR'):
            tag = predecir_pose(self.ult[1], self.ult[2], odom)   # entre fotos: pose actualizada

        if self.estado == 'ACOPLE':
            v, w = self.acople.paso(t, tag)
            if self.acople.estado == 'OK':
                self.registro.append(dict(dock=self.dock, antes=self.acople.antes,
                                          despues=self.acople.despues, reintentos=self.acople.reintentos))
                if odom is None:
                    self.estado, self.motivo = 'FALLA', 'sin /odom al terminar el acople'
                    return 0.0, 0.0
                if self.pit is not None:
                    self.pit.inicio(t, self.dock, odom, self.acople, self.t_llegada)   # error antes + RESET
                if self.al_llegada is not None:
                    self.al_llegada(self.dock)
                if self.puente is not None and self.restantes == 0:
                    self.estado = 'FIN'                     # llegada final: la vuelta ya se cerro en E4
                    return 0.0, 0.0
                self.post = []
                self.sol = None
                self._ir('PIT', t)
                return 0.0, 0.0
            if self.acople.estado == 'FALLA':
                self.registro.append(dict(dock=self.dock, antes=self.acople.antes,
                                          despues=self.acople.despues, reintentos=self.acople.reintentos))
                self.estado, self.motivo = 'FALLA', f'acople en D{self.dock}: {self.acople.motivo}'
            return v, w

        if odom is None:
            return 0.0, 0.0
        x, y, yaw = odom

        if self.estado == 'PIT':
            # Quieto en el dock: la estacion cambia la pieza y se junta la SEGUNDA medida del tag.
            if tag is not None:
                self.post = (self.post + [tag])[-10:]
            if not self._estacion_lista(t):
                return 0.0, 0.0
            if self.pit is not None:
                giro = None if self.ang_imu is None else self.ang_imu * self.gyro_scale
                self.pose_pit = self.pit.fin(t, odom, self.post, self.dock, self.acople.despues, giro, self.pieza)
                self.cd, self.ca = self.pit.cd, self.pit.ca           # escalas recalibradas
            else:
                self.pose_pit = self.acople.despues
            if self.al_pit is not None:
                self.al_pit(self.dock, self.pit_ok, self.pit.filas[-1] if self.pit is not None else None)
            if self.puente is not None and self.dock == 4 and self.vuelta_t0 is not None:
                self.puente.vuelta(self.vuelta_n, self.vuelta_t0, time.time())   # cerro la vuelta E1..E4
                self.vuelta_t0 = None
            if self.restantes == 0:
                self.estado = 'FIN'
                return 0.0, 0.0
            self._planear(odom, t)
            return 0.0, 0.0

        if self.estado == 'GIRO':
            if self.muestras_sesgo is not None:
                # 1) Quieto 1.5 s: el giroscopio deberia marcar 0; lo que marque es SESGO y se resta.
                #    (01/12: marcaba ~2 deg/s quieto -> en un giro de ~6 s sumaba ~12 deg de mas)
                if t - self.t_estado < self.t_sesgo:
                    return 0.0, 0.0
                m = self.muestras_sesgo
                self.muestras_sesgo = None
                if len(m) >= 10 and max(abs(g) for g in m) < 0.08:
                    self.sesgo = sum(m) / len(m)
                self.registro[-1]['sesgo'] = math.degrees(self.sesgo)
                self.imu0 = self.ang_imu
                self.yaw_giro0 = yaw
                self.yaw_ref = norm(yaw + self.phi_obj)
                self.chk = None
                self._ir('GIRO', t)
            falta = norm(self.yaw_ref - yaw)
            if self.ang_imu is not None and self.imu0 is not None:
                # Giro medido DIRECTO con el giroscopio (como giro_imu_prueba.py: 10/10 giros,
                # +-0.8 deg). Frena 1.5 deg antes: el carrito sigue ~1.4 deg por inercia.
                falta = self.phi_obj - (self.ang_imu - self.imu0) * self.gyro_scale
                if abs(falta) <= self.freno_imu:
                    self.w_cmd = 0.0
                    self.yaw_ref = norm(yaw + falta)      # la recta mantiene este rumbo
                    self.x0, self.y0 = x, y
                    self._medir_giro(yaw, 'fin')
                    self._ir('RECTA', t)
                    return 0.0, 0.0
            # seguridad: si se ordena girar y la odometria no avanza 3 deg en 3 s, parar
            medido = (self.ang_imu * self.gyro_scale) if self.ang_imu is not None else yaw
            if self.chk is None or t - self.chk[0] >= 3.0:
                if self.chk is not None and abs(self.w_cmd) > 0.1 and abs(medido - self.chk[1]) < math.radians(3):
                    self.estado, self.motivo = 'FALLA', 'no se registra el giro (revisar /imu y /odom)'
                    return 0.0, 0.0
                self.chk = (t, medido)
            elif self.ang_imu is None and abs(falta) <= self.freno:   # SOLO sin /imu: giro con la odometria
                self.w_cmd = 0.0
                self.x0, self.y0 = x, y
                self._medir_giro(yaw, 'fin')
                self._ir('RECTA', t)
                return 0.0, 0.0
            if t - self.t_estado > 20.0:
                self.estado, self.motivo = 'FALLA', 'giro excedio 20 s'
                return 0.0, 0.0
            deseada = math.copysign(self.w_giro if abs(falta) > math.radians(15) else self.w_lento, falta)
            self.w_cmd += clamp(deseada - self.w_cmd, -self.acel * 0.05, self.acel * 0.05)
            return 0.0, self.w_cmd

        if self.estado == 'RECTA':
            quieto = max(self.pausa_giro, 1.0)
            if 'gyro_quieto' not in self.registro[-1] and t - self.t_estado >= quieto:
                self._medir_giro(yaw, 'quieto')     # incluye lo que siguio girando por inercia
            if t - self.t_estado < self.pausa_giro:
                return 0.0, 0.0                     # pausa para medir el giro a mano
            recorrido = math.hypot(x - self.x0, y - self.y0)
            if tag is not None and -tag[0] < self.dist_acople:
                self.acople = Acople()                 # el tag del dock siguiente ya se ve (< 1,0 m)
                self.ult = (t, tag, odom)
                self.t_llegada = t
                self.acople.paso(t, tag)
                self._ir('ACOPLE', t)
                return 0.0, 0.0
            if recorrido > self.L * self.cd + 0.15:
                self.estado, self.motivo = 'FALLA', f'recorrio {recorrido:.2f} m sin ver el tag {self.dock}'
                return 0.0, 0.0
            w = clamp(1.5 * norm(self.yaw_ref - yaw), -0.3, 0.3)    # mantiene el rumbo planificado
            return self.v, w

        return 0.0, 0.0

    def _estacion_lista(self, t):
        """Sin MQTT: espera t_estacion. Con MQTT: pide el cambio a la estacion y espera su resultado."""
        if self.puente is None:
            self.pit_ok = True
            return t - self.t_estado >= self.t_estacion
        if self.sol is None:
            if self.dock == 1 and self.vuelta_t0 is None:         # E1 abre una vuelta nueva
                self.vuelta_n += 1
                self.vuelta_t0 = time.time()
                self.tramos_vuelta = 0
            dx, dy, dth = self.acople.despues
            self.puente.solicitar(self.dock, dx, dy, dth, self.pieza)
            self.sol = (t, 1)
            return False
        r = self.puente.resultado(self.dock)
        if r is not None and r.get('ok'):
            self.pieza = r.get('pieza_dejo')
            self.puente.evento('pit_ok', estacion=self.dock)
            self.aviso = ''
            self.pit_ok = True
            return True
        vencido = t - self.sol[0] > T_ESPERA_ESTACION
        if r is not None or vencido:                              # rechazo o sin respuesta
            self.aviso = f'E{self.dock}: ' + ('rechazo' if r is not None else 'sin respuesta')
            if self.sol[1] < 2:                                   # un segundo intento
                dx, dy, dth = self.acople.despues
                self.puente.solicitar(self.dock, dx, dy, dth, self.pieza)
                self.sol = (t, self.sol[1] + 1)
                return False
            self.pit_ok = False
            return True                                           # sigue: esa vuelta no sera valida
        return False

    def reiniciar_vuelta(self, t):
        """Botón "reiniciar_vuelta" del tablero: se aborta la vuelta en curso y se empieza otra vez
        desde E1. El carrito queda quieto; se lo pone a mano antes de D1 y se pulsa "iniciar"."""
        if self.vuelta_t0 is not None:               # la vuelta se repite: devuelve sus tramos
            self.restantes += self.tramos_vuelta
            self.vuelta_n -= 1                       # E1 la vuelve a abrir con el mismo numero
            self.vuelta_t0 = None
        self.tramos_vuelta = 0
        self.dock, self.pieza = 1, None              # E1 espera el carrito vacio
        self.acople = Acople()
        self.estado, self.t_estado, self.t_llegada = 'ACOPLE', t, t
        self.ult = self.yaw_eje = self.muestras_sesgo = self.sol = self.chk = None
        self.desfase, self.post, self.w_cmd = [], [], 0.0
        if self.pit is not None:
            # el carrito se reposiciona a mano: sin prediccion (ancla) ni escalas con ese tramo
            self.pit.previo = self.pit.fila = self.pit.ancla = None
        self.aviso = 'vuelta reiniciada desde el tablero'

    def ultimo_pit(self):
        """Error de odometria del ultimo pit, para el tablero (o None)."""
        if self.pit is None or not self.pit.filas:
            return None
        f = self.pit.filas[-1]
        r = lambda v: None if v is None else round(v, 1)   # noqa: E731
        return {'dock': f['dock'], 'antes_cm': r(f.get('odom_antes_cm')), 'despues_cm': r(f.get('odom_despues_cm'))}

    def _medir_giro(self, yaw, cuando):
        """Guarda cuanto se giro segun el giroscopio y segun la odometria."""
        r = self.registro[-1]
        r['pedido'] = math.degrees(self.phi_obj)
        if self.ang_imu is not None and self.imu0 is not None:
            r['gyro_' + cuando] = math.degrees((self.ang_imu - self.imu0) * self.gyro_scale)
        if self.yaw_giro0 is not None:
            r['odom_' + cuando] = math.degrees(norm(yaw - self.yaw_giro0))

    def imu(self, gz, dt):
        """Suma el giro del giroscopio (rad/s * s). Lo llama el nodo con cada /imu."""
        if not math.isfinite(gz):
            return
        if self.muestras_sesgo is not None:
            self.muestras_sesgo.append(gz)
        if 0.0 < dt <= 0.2:
            self.ang_imu = (self.ang_imu or 0.0) + (gz - self.sesgo) * dt
        elif self.ang_imu is None:
            self.ang_imu = 0.0

    def _planear(self, odom, t):
        """Desde la pose medida en el dock actual hacia la cruz del siguiente (2 m a la izquierda)."""
        dx, dy, dth = self.pose_pit or self.acople.despues
        th = math.radians(dth)
        ex, ey = 0.0 - dx, self.lado - dy           # vector a la cruz siguiente, en el marco del dock
        self.phi = norm(math.atan2(ey, ex) - th)
        self.L = math.hypot(ex, ey)
        # compensacion fija: se piden giro_extra grados de mas (por defecto 0)
        # El giro lo mide el giroscopio directo (preciso en 6 s): no se escala con ca (ca es de la
        # odometria y se usa en la prediccion de pose del pit).
        self.phi_obj = self.phi + math.copysign(self.giro_extra, self.phi)
        self.yaw_ref = norm(odom[2] + self.phi_obj)
        self.yaw_giro0 = odom[2]
        self.imu0 = self.ang_imu
        self.muestras_sesgo = []
        self.yaw_eje = norm(odom[2] - th + math.pi / 2)   # el dock siguiente esta girado 90 deg a la izquierda
        self.desfase = []
        self.registro[-1].update(phi=math.degrees(self.phi), L=self.L)
        self.dock = self.dock % 4 + 1
        self.restantes -= 1
        self.tramos_vuelta += 1
        self.w_cmd = 0.0
        self.chk = None
        self._ir('GIRO', t)


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Float32MultiArray

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('tramo')
    node.declare_parameter('dock_inicial', 1)
    node.declare_parameter('tramos', 1)
    node.declare_parameter('giro_extra_deg', 0.0)   # grados de mas en cada giro
    node.declare_parameter('pausa_giro', 0.0)       # s quieto tras cada giro (para medirlo)
    node.declare_parameter('t_estacion', 3.0)       # s quieto en cada dock (estacion simulada)
    node.declare_parameter('yaw_cam_deg', 0.5)      # MISMO valor que en camara_apriltag.py
    node.declare_parameter('broker', '')            # IP del broker MQTT ('' = sin MQTT, estacion simulada)
    node.declare_parameter('equipo', 4)             # numero de equipo del contrato (eqNN)
    node.declare_parameter('sin_largada', False)    # True: no espera la fase carrera (pruebas)
    node.declare_parameter('esperar_iniciar', False)  # True: quieto hasta el boton "iniciar" del tablero
    node.declare_parameter('topico_bateria', '/battery')  # si no existe, se busca uno con 'batt'/'volt'
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    pub_med = node.create_publisher(Float32MultiArray, '/pit/medicion', 10)     # para el bag
    pub_cal = node.create_publisher(Float32MultiArray, '/pit/calibracion', 10)
    ev = Evidencias()
    tr = Tramos(int(node.get_parameter('dock_inicial').value), int(node.get_parameter('tramos').value),
                giro_extra=math.radians(float(node.get_parameter('giro_extra_deg').value)),
                pausa_giro=float(node.get_parameter('pausa_giro').value),
                t_estacion=float(node.get_parameter('t_estacion').value),
                pit=Pit(int(node.get_parameter('dock_inicial').value), ruta=ev.ruta('pits.csv')))
    broker = str(node.get_parameter('broker').value)
    if broker:
        from puente_mqtt import PuenteCarro
        tr.puente = PuenteCarro(int(node.get_parameter('equipo').value), broker,
                                exigir_carrera=not bool(node.get_parameter('sin_largada').value),
                                esperar_iniciar=bool(node.get_parameter('esperar_iniciar').value),
                                ruta_mensajes=ev.ruta('mensajes.csv'))
        tr.puente.al_intervenir = lambda ts, tipo, origen, desc: ev.intervencion(tipo, origen, desc, ts)
        node.get_logger().info(f'MQTT: broker {broker}, equipo {tr.puente.eq:02d}')
    global YAW_CAM
    YAW_CAM = math.radians(float(node.get_parameter('yaw_cam_deg').value))
    node.get_logger().info(f'giro_extra = {tr.giro_extra * 57.2958:.1f} deg por giro, '
                           f'yaw_cam = {math.degrees(YAW_CAM):.1f} deg')
    ruta = ev.ruta('tramo.csv')

    def al_pit(dock, ok, fila):
        ev.pit(dock, ok)
        if fila is not None:
            g = lambda k: float('nan') if fila.get(k) is None else float(fila[k])   # noqa: E731
            pub_med.publish(Float32MultiArray(data=[float(dock), g('acople_despues_cm'), g('acople_despues_deg'),
                                                    g('odom_antes_cm'), g('odom_despues_cm'), g('t_pit_s')]))
            pub_cal.publish(Float32MultiArray(data=[float(dock), float(tr.cd), float(tr.ca)]))
    tr.al_llegada = ev.llegada
    tr.al_pit = al_pit
    f = open(ruta, 'w', newline='')
    out = csv.writer(f)
    out.writerow(['t', 'estado', 'dock', 'x', 'y', 'yaw', 'tag_id', 'dx', 'dy', 'dth', 'v', 'w', 'imu_deg'])
    st = {'odom': None, 'tag': None, 'odom_t': -1e9, 'pausa': 0.0, 'parado_desde': None, 'motivo': ''}
    t0 = time.monotonic()

    def on_odom(m):
        p = m.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st['odom'] = (p.position.x, p.position.y, yaw)
        st['odom_t'] = time.monotonic() - t0

    imu_t = {'prev': None, 'ult': None}

    def on_imu(m):
        # dt con la hora del mensaje (como giro_imu_prueba.py); si es invalida, hora de llegada
        ahora = time.monotonic()
        sello = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        dt = 0.0
        if imu_t['prev'] is not None:
            dt = sello - imu_t['sello']
            if not 0.0 < dt <= 0.2:
                dt = ahora - imu_t['prev']
        imu_t['prev'], imu_t['sello'] = ahora, sello
        tr.imu(m.angular_velocity.z, dt)
        a, g = m.linear_acceleration, m.angular_velocity
        imu_t['ult'] = (a.x, a.y, a.z, g.x, g.y, g.z)

    # ---- bateria: el topico y su tipo cambian segun la imagen del robot; se busca solo
    bat = {'v': None, 'sub': None, 't': -1e9}
    pedido_bat = str(node.get_parameter('topico_bateria').value)

    def a_voltios(m):
        v = getattr(m, 'voltage', None)
        if v is None:
            v = getattr(m, 'data', None)
        try:
            v = float(v)
        except (TypeError, ValueError):
            return None
        if v > 100:
            v /= 100.0                               # centivoltios
        elif v > 30:
            v /= 10.0                                # decivoltios (p. ej. 124 = 12.4 V)
        return round(v, 2) if 3.0 < v < 30.0 else None

    def on_bat(m):
        v = a_voltios(m)
        if v is not None:
            bat['v'] = v

    def buscar_bateria(ahora):
        if bat['sub'] is not None or ahora - bat['t'] < 2.0:
            return
        bat['t'] = ahora
        import importlib
        try:
            lista = node.get_topic_names_and_types()
        except Exception:                            # noqa: BLE001
            return
        candidatos = [x for x in lista if x[0] == pedido_bat] or \
                     [x for x in lista if 'batt' in x[0].lower() or 'volt' in x[0].lower()]
        for nombre, tipos in candidatos:
            for tipo in tipos:
                paq, _, clase = tipo.partition('/msg/')
                if paq not in ('std_msgs', 'sensor_msgs'):
                    continue
                try:
                    msg = getattr(importlib.import_module(f'{paq}.msg'), clase)
                except (ImportError, AttributeError):
                    continue
                bat['sub'] = node.create_subscription(msg, nombre, on_bat, qos_profile_sensor_data)
                print(f'  bateria: {nombre} ({tipo})', flush=True)
                return

    def on_tag(m):
        d = list(m.data)
        if int(d[0]) != tr.dock:                 # 07/12: otro tag a la vista (otra pista): se ignora
            return
        st['tag'] = (d[0], d[1], d[2], d[3], d[4], d[6]) if len(d) >= 7 else tuple(d[:4])

    def loop():
        t_real = time.monotonic() - t0
        buscar_bateria(t_real)
        if tr.puente is not None and tr.puente.tomar_reinicio():
            tr.reiniciar_vuelta((st['parado_desde'] if st['parado_desde'] is not None else t_real) - st['pausa'])
            ev.reiniciar_vuelta()
            print('  [tablero] vuelta reiniciada: pon el carrito antes de D1 y pulsa "iniciar"', flush=True)
        tag, st['tag'] = st['tag'], None
        odom = st['odom'] if t_real - st['odom_t'] < 0.5 else None   # sin /odom reciente => quieto
        if tr.puente is not None and not tr.puente.puede_moverse():
            # sin largada, bandera roja o sin broker: quieto y el reloj de la maquina se congela
            if st['parado_desde'] is None:
                st['parado_desde'] = t_real
            motivo = tr.puente.motivo_parado()
            if motivo != st['motivo']:
                print(f'  [parado] {motivo}')
                st['motivo'] = motivo
            pub.publish(Twist())
            ev.sensores(st['odom'], 0.0, 0.0, imu_t['ult'], bat['v'])
            tr.puente.telemetria(estado='ESTOP' if tr.puente.estop else 'PARADO', vuelta=tr.vuelta_n,
                                 dock=tr.dock, pieza=tr.pieza, bateria=bat['v'], pit=tr.ultimo_pit())
            return
        if st['parado_desde'] is not None:
            st['pausa'] += t_real - st['parado_desde']
            st['parado_desde'], st['motivo'] = None, ''
            print('  [en marcha]')
        t = t_real - st['pausa']
        v, w = tr.paso(t, odom, tag)
        if tr.puente is not None:
            o = st['odom']
            tr.puente.telemetria(pose=None if o is None else {'x': round(o[0], 3), 'y': round(o[1], 3),
                                                              'th': round(o[2], 3)},
                                 velocidad=round(v, 3), w=round(w, 3), vuelta=tr.vuelta_n, estado=tr.estado,
                                 dock=tr.dock, pieza=tr.pieza, cd=round(tr.cd, 4), ca=round(tr.ca, 4),
                                 bateria=bat['v'], pit=tr.ultimo_pit())
        tw = Twist()
        tw.linear.x, tw.angular.z = float(v), float(w)
        pub.publish(tw)
        ev.sensores(st['odom'], v, w, imu_t['ult'], bat['v'])
        o = st['odom'] or (float('nan'),) * 3
        out.writerow([f'{t:.3f}', tr.estado, tr.dock] + [f'{x:.4f}' for x in o]
                     + ([f'{x:.4f}' for x in tag[:4]] if tag else ['', '', '', '']) + [f'{v:.3f}', f'{w:.3f}',
                        '' if tr.ang_imu is None else f'{math.degrees(tr.ang_imu * tr.gyro_scale):.2f}'])

    node.create_subscription(Odometry, '/odom', on_odom, 10)
    node.create_subscription(Imu, '/imu', on_imu, qos_profile_sensor_data)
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
        ev.cerrar()
        fmt = lambda p: 'sin dato' if p is None else f'dx={p[0]*100:+.1f} dy={p[1]*100:+.1f} cm dth={p[2]:+.1f} deg'
        print(f'\n{tr.estado} {tr.motivo}')
        for r in tr.registro:
            print(f"  D{r['dock']}: ANTES {fmt(r['antes'])} | DESPUES {fmt(r['despues'])} | reintentos {r['reintentos']}"
                  + (f" | giro {r['phi']:+.1f} deg, recta {r['L']:.2f} m" if 'phi' in r else ''))
            if 'pedido' in r:
                g = lambda k: f"{r[k]:+.1f}" if k in r else '-'
                print(f"      sesgo giroscopio {g('sesgo')} deg/s | giro pedido {r['pedido']:+.1f} | giroscopio {g('gyro_fin')} al frenar, {g('gyro_quieto')} quieto"
                      f" | odometria {g('odom_fin')} al frenar, {g('odom_quieto')} quieto")
        print()
        for linea in tr.pit.resumen():
            print(linea)
        print(f'  Evidencia en {ev.carpeta}/')
        if tr.puente is not None:
            print(f'  MQTT: {tr.vuelta_n} vuelta(s) iniciadas, pieza a bordo {tr.pieza}. {tr.aviso}')
            tr.puente.cerrar()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
