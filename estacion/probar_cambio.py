#!/usr/bin/env python3
"""Prueba un cambio de pieza sin MQTT (el carrito acoplado y la pose escrita a mano).

    python3 probar_cambio.py --estacion 1                           # pose 0, brazo real
    python3 probar_cambio.py --estacion 2 --pose 0.01 -0.02 3 --pieza A
    python3 probar_cambio.py --estacion 1 --simulado                # sin brazo: imprime los movimientos

Para la pose real: en la Pi,  ros2 topic echo /tag/dock --once  -> data[1], data[2], data[3].
"""
import argparse

from brazo import Brazo, BrazoSimulado
from estrategia import TRAE, EstrategiaDeCambio


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--estacion', type=int, required=True, choices=[1, 2, 3, 4])
    ap.add_argument('--pose', type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=('DX', 'DY', 'DTH'))
    ap.add_argument('--pieza', default=None, help='pieza que trae el carrito (A, B, C). Por defecto la esperada.')
    ap.add_argument('--velocidad', type=int, default=30)
    ap.add_argument('--puerto_brazo', default=None, help='por defecto el primer /dev/ttyUSB*')
    ap.add_argument('--simulado', action='store_true')
    ap.add_argument('--puntos', default=None, help='archivo de puntos (por defecto puntos_E<n>.json)')
    args = ap.parse_args()

    b = BrazoSimulado() if args.simulado else Brazo(args.puerto_brazo, velocidad=args.velocidad)
    e = EstrategiaDeCambio(b, args.estacion, args.puntos, velocidad=args.velocidad)
    pieza = args.pieza if args.pieza is not None else TRAE[args.estacion]
    e.preparar()                                   # E1: pre-agarre (como en la carrera)
    r = e.cambiar(tuple(args.pose), pieza)
    print(f'\nResultado: ok={r.ok}  pieza_dejo={r.pieza_dejo}  t_cambio={r.t_cambio:.1f} s  error={r.error}')
    if e.pendiente_deposito:                        # E4: deposita después de soltar al carrito
        e.pendiente_deposito = False
        e._al_deposito()
    b.home()
    if args.simulado:
        for paso in b.registro:
            print('  ', *paso)


if __name__ == '__main__':
    main()
