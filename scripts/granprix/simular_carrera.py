#!/usr/bin/env python3
"""Carrera simulada SIN ROS ni carrito: el mismo tramo.py + pit.py + puente_mqtt.py contra Race Control.

Sirve para probar el MQTT en una laptop:
    1) amqtt                                   (broker)
    2) pc-race                                 (Race Control, del repo del profe)
    3) python3 estacion/estacion_mqtt.py --todas                      (las 4 estaciones simuladas)
    4) python3 scripts/granprix/simular_carrera.py --vueltas 1 --equipo 4
    5) En el tablero (http://127.0.0.1:8080) o la consola de pc-race:  tanda 4  y  carrera

El carrito simulado tiene errores de odometría y ruido en el tag, como el real. --rapidez acelera el
movimiento (el cambio de pieza de la estación sigue en tiempo real).
"""
import argparse
import math
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tramo  # noqa: E402
from pit import Pit, origen_dock  # noqa: E402
from evidencias import Evidencias  # noqa: E402
from puente_mqtt import PuenteCarro  # noqa: E402


BATERIA_SIM = 12.3   # V, valor fijo del simulador (en el carro real se lee del robot)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--broker', default='localhost')
    ap.add_argument('--equipo', type=int, default=4)
    ap.add_argument('--vueltas', type=int, default=1)
    ap.add_argument('--rapidez', type=float, default=5.0, help='veces más rápido que el real')
    ap.add_argument('--sin_largada', action='store_true')
    a = ap.parse_args()
    random.seed(1)
    tramo.T_ESPERA_ESTACION = 25.0 * a.rapidez       # la espera es en tiempo simulado
    ev = Evidencias()
    puente = PuenteCarro(a.equipo, a.broker, exigir_carrera=not a.sin_largada, ruta_mensajes=ev.ruta('mensajes.csv'))
    puente.al_intervenir = lambda ts, tipo, origen, desc: ev.intervencion(tipo, origen, desc, ts)
    tr = tramo.Tramos(1, 4 * a.vueltas, pit=Pit(1, ruta=ev.ruta('pits.csv')), puente=puente)
    tr.al_llegada = ev.llegada
    tr.al_pit = lambda dock, ok, fila: ev.pit(dock, ok)
    yc = tramo.YAW_CAM
    X, Y, TH = -0.45, 0.03, math.radians(3)            # parte cerca de D1
    ox = oy = oth = 0.0
    dt, t, v, w = 0.05, 0.0, 0.0, 0.0
    previo, motivo = None, ''
    print('Esperando la largada de Race Control...' if not a.sin_largada else 'Sin esperar largada.')
    while tr.estado not in ('FIN', 'FALLA'):
        time.sleep(dt / a.rapidez)
        if puente.tomar_reinicio():                    # botón "reiniciar_vuelta": de vuelta antes de D1
            tr.reiniciar_vuelta(t)
            ev.reiniciar_vuelta()
            X, Y, TH = -0.45, 0.03, math.radians(3)
            print('  [tablero] vuelta reiniciada')
        if not puente.puede_moverse():
            if puente.motivo_parado() != motivo:
                motivo = puente.motivo_parado()
                print('  [parado]', motivo)
            puente.telemetria(estado='ESTOP' if puente.estop else 'PARADO', vuelta=tr.vuelta_n, dock=tr.dock,
                              pieza=tr.pieza, bateria=BATERIA_SIM, pit=tr.ultimo_pit())
            continue
        motivo = ''
        Xd, Yd, psi = origen_dock(tr.dock)
        c, s = math.cos(-psi), math.sin(-psi)
        dx, dy = c * (X - Xd) - s * (Y - Yd), s * (X - Xd) + c * (Y - Yd)
        dth = tramo.norm(TH - psi)
        camx, camy = dx + tramo.C_F * math.cos(dth), dy + tramo.C_F * math.sin(dth)
        vx, vy = tramo.D_TAG - camx, -camy
        ang = dth + yc
        z = vx * math.cos(ang) + vy * math.sin(ang)
        left = -vx * math.sin(ang) + vy * math.cos(ang)
        med = None
        if 0.15 < z < 1.3 and abs(math.atan2(left, z)) < math.radians(38) and random.random() < 0.75:
            nz = 0.002 + 0.01 * z
            med = (tr.dock, dx + random.gauss(0, nz), dy + random.gauss(0, nz),
                   math.degrees(dth) + random.gauss(0, 1 + 10 * max(0, z - 0.5)), z, -left)
        tr.imu(w, dt)
        v, w = tr.paso(t, (ox, oy, oth), med)
        X += v * dt * math.cos(TH); Y += v * dt * math.sin(TH); TH = tramo.norm(TH + w * dt)
        ox += 1.02 * v * dt * math.cos(oth); oy += 1.02 * v * dt * math.sin(oth); oth = tramo.norm(oth + w * dt)
        t += dt
        ev.sensores((ox, oy, oth), v, w, (0.0, 0.0, 9.8, 0.0, 0.0, w), BATERIA_SIM)
        puente.telemetria(pose={'x': round(ox, 3), 'y': round(oy, 3), 'th': round(oth, 3)}, velocidad=round(v, 3),
                          vuelta=tr.vuelta_n, estado=tr.estado, dock=tr.dock, pieza=tr.pieza,
                          bateria=BATERIA_SIM, pit=tr.ultimo_pit())
        if (tr.estado, tr.dock) != previo:
            print(f'  -> {tr.estado} (D{tr.dock})  pieza a bordo: {tr.pieza}  {tr.aviso}', flush=True)
            previo = (tr.estado, tr.dock)
    print(f'\n{tr.estado} {tr.motivo} | vueltas iniciadas {tr.vuelta_n} | pieza a bordo {tr.pieza}')
    for linea in tr.pit.resumen():
        print(linea)
    ev.cerrar()
    print(f'Evidencia en {ev.carpeta}/')
    time.sleep(0.5)
    puente.cerrar()


if __name__ == '__main__':
    main()
