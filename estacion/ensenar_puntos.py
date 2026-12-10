#!/usr/bin/env python3
"""Enseña los puntos de una estación moviendo el brazo con la mano (como en el parcial del G4).

    python3 ensenar_puntos.py --estacion 1                 # todo, en orden
    python3 ensenar_puntos.py --estacion 1 --solo almacen  # solo un punto
    python3 ensenar_puntos.py --estacion 1 --solo calibrar # solo la calibración de la cuna

Puntos (se guardan en puntos_E<n>.json, junto a este archivo):
  home      posición segura, lejos del carrito.
  almacen   donde se TOMA la pieza nueva (E1, E2, E3). Puede tener varias posiciones.
  deposito  donde se DEJA la pieza que trae el carrito (E2, E3, E4). Puede tener varias.
  cuna      el cubo en la cuna del carrito acoplado. Se enseña DOS veces, con el carrito en dos
            poses medidas por su cámara: así se calcula cómo compensar dx, dy, dth.

Cómo enseñar un punto de agarre: el cubo puesto en su lugar, la pinza ABIERTA con los dedos a
los lados del cubo, a media altura, lo más vertical posible. Luego se prueba cerrando.
"""
import argparse
import datetime
import json
import os
import sys
import time

from brazo import Brazo, FalloBrazo
from estrategia import LLEVA, TRAE
from geometria import calibrar_phi, desplazamiento_brazo

AQUI = os.path.dirname(os.path.abspath(__file__))
PASO_MAX = 30.0          # mm o grados por comando de teclado
Z_MIN = 40.0             # mm: más abajo la pinza podría chocar


def archivo(n):
    return os.path.join(AQUI, f'puntos_E{n}.json')


def cargar(n):
    if os.path.exists(archivo(n)):
        with open(archivo(n), encoding='utf-8') as f:
            return json.load(f)
    return {'estacion': n, 'puntos': {}, 'calibracion': {}}


def guardar(n, datos):
    datos['actualizado'] = datetime.datetime.now().isoformat(timespec='seconds')
    with open(archivo(n), 'w', encoding='utf-8') as f:
        json.dump(datos, f, indent=2, ensure_ascii=False)
    print(f'    guardado en {archivo(n)}')


def preguntar(texto):
    r = input(f'\n>>> {texto}\n    [Enter = sí, s = saltar, q = salir] ').strip().lower()
    if r == 'q':
        sys.exit('Saliendo.')
    return r != 's'


def leer_pose(etiqueta):
    print(f'\n    Pose del carrito {etiqueta}. En la Pi:  ros2 topic echo /tag/dock --once')
    print('    data: [id, dx, dy, dth, ...] -> escribe dx dy dth (m, m, grados). Ej: 0.004 -0.012 1.5')
    while True:
        t = input('    dx dy dth = ').replace(',', ' ').split()
        try:
            dx, dy, dth = (float(v) for v in t)
            if abs(dx) > 0.3 or abs(dy) > 0.3:      # 07/12: se escribió en cm (p. ej. 1.7 en vez de 0.017)
                dx, dy = dx / 100.0, dy / 100.0
                print(f'    (parecían centímetros: uso dx={dx:.3f} m, dy={dy:.3f} m)')
            return dx, dy, dth
        except ValueError:
            print('    escribe 3 números separados por espacio')


def ajustar_con_teclado(b):
    print('    Ajuste fino: x 5 | y -3 | z -2 | rz 10 (mm o grados, máx 30) | abrir | cerrar | ok')
    obj = b.coords()
    ejes = {'x': 0, 'y': 1, 'z': 2, 'rz': 5}
    while True:
        cmd = input(f'    x={obj[0]:.0f} y={obj[1]:.0f} z={obj[2]:.0f} rz={obj[5]:.0f} > ').strip().lower()
        if cmd == 'ok':
            return
        if cmd in ('abrir', 'cerrar'):
            (b.abrir if cmd == 'abrir' else b.cerrar)()
            continue
        partes = cmd.split()
        if len(partes) != 2 or partes[0] not in ejes:
            continue
        try:
            d = float(partes[1])
        except ValueError:
            continue
        if abs(d) > PASO_MAX:
            print(f'    máximo {PASO_MAX:.0f} por comando')
            continue
        nuevo = list(obj)
        nuevo[ejes[partes[0]]] += d
        if nuevo[2] < Z_MIN:
            print(f'    z no baja de {Z_MIN:.0f} mm')
            continue
        try:
            obj = b.ir_coords(nuevo, 15, lineal=True)
        except FalloBrazo as e:
            print(f'    OJO: {e}. Prueba otro paso.')
            obj = b.coords()


def ensenar_a_mano(b, que, agarre=True):
    """Suelta motores, la persona lleva la pinza, se bloquea, ajuste fino y prueba de agarre."""
    while True:
        b.abrir()
        input(f'    1) SOSTÉN EL BRAZO con las dos manos. Enter = se sueltan los motores.')
        b.soltar()
        input(f'    2) Lleva la pinza a: {que}.\n'
              '       Mantenlo QUIETO ahí y presiona Enter (los motores se bloquean). ')
        b.bloquear()
        r = input('    3) Enter = así está bien · a = ajustar con el teclado · r = repetir: ').strip().lower()
        if r == 'r':
            continue
        if r == 'a':
            ajustar_con_teclado(b)
        if agarre:
            b.cerrar()
            bien = input('    4) ¿La pinza cerrada sujeta bien el cubo? [Enter = sí, n = no] ').strip().lower()
            b.abrir()
            if bien == 'n':
                continue
        p = {'coords': b.coords(), 'angulos': b.angulos()}
        print(f'       coords {p["coords"]}')
        arriba = list(p['coords'])
        arriba[2] += 50
        try:
            b.ir_coords(arriba, 15, lineal=True)          # sube 5 cm antes de seguir
        except FalloBrazo:
            pass
        return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--estacion', type=int, required=True, choices=[1, 2, 3, 4])
    ap.add_argument('--solo', default='', help='home, almacen, deposito, calibrar, cuna, cuna2, cuna_arriba')
    ap.add_argument('--puerto', default=None, help='por defecto el primer /dev/ttyUSB*')
    args = ap.parse_args()
    n = args.estacion
    datos = cargar(n)
    b = Brazo(args.puerto, velocidad=25)
    print(f'Brazo conectado. Estación E{n}: trae {TRAE[n]}, lleva {LLEVA[n]}.')
    solo = args.solo

    if solo in ('', 'home') and preguntar('Zona despejada. ¿Llevo el brazo a HOME y lo guardo?'):
        b.home()
        datos['puntos']['home'] = {'coords': b.coords(), 'angulos': b.angulos()}
        guardar(n, datos)

    if LLEVA[n] and solo in ('', 'almacen'):
        lista = []
        while preguntar(f'¿Enseño la posición {len(lista) + 1} del ALMACÉN (pieza {LLEVA[n]} nueva)?'):
            lista.append(ensenar_a_mano(b, f'el cubo {LLEVA[n]} en el almacén, posición {len(lista) + 1}'))
            datos['puntos']['almacen'] = lista
            guardar(n, datos)
            b.home()

    if TRAE[n] and solo in ('', 'deposito'):
        lista = []
        while preguntar(f'¿Enseño la posición {len(lista) + 1} del DEPÓSITO (donde se deja la {TRAE[n]})?'):
            lista.append(ensenar_a_mano(b, f'el cubo puesto en el depósito, posición {len(lista) + 1}'))
            datos['puntos']['deposito'] = lista
            guardar(n, datos)
            b.home()

    if solo in ('', 'calibrar') and preguntar('Calibración de la CUNA: carrito ACOPLADO en la cruz con un cubo '
                                              'en su cuna. ¿Empezamos?'):
        pose0 = leer_pose('en la cruz (pose 1)')
        c0 = ensenar_a_mano(b, 'el cubo en la cuna del carrito (pose 1)')
        b.home()
        print('\n    Ahora EMPUJA el carrito hacia adelante 2-3 cm (hacia el tag), sin girarlo.')
        pose1 = leer_pose('adelantado (pose 2)')
        c1 = ensenar_a_mano(b, 'el cubo en la cuna del carrito (pose 2)')
        b.home()
        try:
            phi, escala, nominal = calibrar_phi(c0['coords'], pose0, c1['coords'], pose1)
        except ValueError as e:
            print(f'    No pude calibrar: {e}. Repite con --solo calibrar.')
            return
        nominal[5] -= pose0[2]                       # la pinza "sin giro" del carrito (signo +1)
        print(f'\n    phi = {phi:.1f}°   escala = {escala:.2f} (debería estar entre 0.8 y 1.2)')
        if not 0.8 <= escala <= 1.2:
            print('    OJO: la escala no cuadra. Revisa que las poses (dx dy dth) estén en metros y repite.')
            if not preguntar('¿Guardar igual?'):
                return
        datos['puntos']['cuna'] = {'coords': nominal, 'angulos': c0['angulos'],
                                   'pose1': list(pose0), 'coords_pose1': c0['coords'],
                                   'pose2': list(pose1), 'coords_pose2': c1['coords']}
        datos['calibracion'] = {'phi_deg': round(phi, 2), 'escala': round(escala, 3), 'signo_giro': 1}
        guardar(n, datos)

    if solo == 'cuna':
        # 04/12: con el carrito ACOPLADO SOLO (tramo.py, tramos:=0). La pose DESPUES de tramo.py
        # es confiable (el ángulo sale de la odometría). Se enseña el punto exacto de SOLTAR.
        pose = leer_pose('acoplado (DESPUES de tramo.py, pasado a metros: cm/100)')
        cal = datos.get('calibracion') or {}
        if not (0.8 <= cal.get('escala', 0) <= 1.2) or abs(cal.get('phi_deg', 99)) > 30:
            cal = {'phi_deg': 2.79, 'escala': 0.947, 'signo_giro': 1}   # 1a calibración (empuje recto)
            datos['calibracion'] = cal
        c = ensenar_a_mano(b, 'la cuna, con un cubo puesto ADENTRO: pinza ABIERTA y vertical, centrada, '
                              'con la punta de los dedos rodeando solo el BORDE DE ARRIBA del cubo', agarre=False)
        ax, ay = desplazamiento_brazo(pose[0], pose[1], pose[2], cal['phi_deg'])
        nominal = list(c['coords'])
        nominal[0] -= ax
        nominal[1] -= ay
        nominal[5] -= cal.get('signo_giro', 1) * pose[2]
        datos['puntos']['cuna'] = {'coords': nominal, 'angulos': c['angulos'],
                                   'pose1': list(pose), 'coords_pose1': c['coords']}
        guardar(n, datos)
        b.home()
        solo = 'cuna_arriba'                         # y enseguida el punto de arriba

    if solo == 'cuna2':
        # 2a muestra de la cuna con el carrito acoplado MÁS A UN LADO que la 1a (>= 2 cm de diferencia en dy)
        pose = leer_pose('acoplado, 2a muestra (DESPUES de tramo.py, en metros)')
        c = ensenar_a_mano(b, 'la cuna, con un cubo ADENTRO: pinza ABIERTA y vertical, centrada, '
                              'con la punta de los dedos rodeando solo el BORDE DE ARRIBA del cubo', agarre=False)
        b.home()
        a = ensenar_a_mano(b, '4-5 cm JUSTO ENCIMA del cubo de la cuna, pinza ABIERTA y vertical', agarre=False)
        b.home()
        datos['puntos']['cuna_b'] = {'pose': list(pose), 'angulos': c['angulos'], 'arriba': a['angulos']}
        guardar(n, datos)
        dy1 = datos['puntos'].get('cuna', {}).get('pose1', [0, 0, 0])[1]
        if abs(pose[1] - dy1) < 0.015:
            print(f'    OJO: dy {pose[1]:+.3f} casi igual a la 1a muestra ({dy1:+.3f}); necesita >= 2 cm de diferencia')

    if solo in ('', 'cuna_arriba') and preguntar('CUNA ARRIBA: carrito en la cruz. ¿Enseño el punto ~5 cm SOBRE la cuna?'):
        p = ensenar_a_mano(b, 'unos 5 cm SOBRE la cuna, pinza ABIERTA y vertical (sin cubo)', agarre=False)
        datos['puntos']['cuna_arriba'] = p
        guardar(n, datos)
        b.home()

    print('\nRESUMEN:', json.dumps({k: (len(v) if isinstance(v, list) else 'ok')
                                    for k, v in datos['puntos'].items()}), datos.get('calibracion'))


if __name__ == '__main__':
    main()
