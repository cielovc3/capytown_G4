#!/usr/bin/env python3
"""Qué tiene enseñado un brazo y qué hizo en sus últimos cambios. También fija su ajuste.

    python3 diagnostico.py 3                 # revisa la estación E3
    python3 diagnostico.py 3 --ajuste 1.5    # gira la base 1,5° en la cuna (de lado a lado, ~4 mm/°;
                                             # el signo depende del brazo: probar y mirar)
    python3 diagnostico.py 2 --radial 8      # pinza 8 mm más lejos del brazo (- = más cerca)
    python3 diagnostico.py 3 --altura 10     # pinza 10 mm más ARRIBA en la cuna (- = más abajo)
    python3 diagnostico.py 3 --modo 6dof     # deploy.sh lanzará este brazo con la estrategia 6-DOF

El ajuste se guarda en puntos_E<n>.json (calibracion.ajuste_base_deg): es propio de cada brazo
y no cambia el código. Si la cuna se enseñó con la pose en cm, la corrige a metros y la guarda.
"""
import argparse
import glob
import json
import os

from estrategia import normalizar_cm

AQUI = os.path.dirname(os.path.abspath(__file__))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('estacion', type=int, choices=[1, 2, 3, 4])
    ap.add_argument('--ajuste', type=float, default=None, help='grados de la base en la cuna (gira de lado a lado)')
    ap.add_argument('--modo', choices=['normal', '6dof'], default=None,
                    help='6dof: deploy.sh usa estrategia_6dof_experimental.py (sin auto-dy) en este brazo')
    ap.add_argument('--altura', type=float, default=None, help='mm en la cuna: + más arriba, - más abajo')
    ap.add_argument('--radial', type=float, default=None, help='mm en la cuna: + lejos del brazo, - hacia el brazo')
    a = ap.parse_args()
    n = a.estacion
    ruta = os.path.join(AQUI, f'puntos_E{n}.json')
    if not os.path.exists(ruta):
        print(f'No existe {ruta}: este brazo no tiene puntos de E{n}.')
        return
    d = json.load(open(ruta))
    cambio = normalizar_cm(d)
    if a.ajuste is not None:
        d.setdefault('calibracion', {'phi_deg': 2.79, 'escala': 0.947, 'signo_giro': 1})
        d['calibracion']['ajuste_base_deg'] = a.ajuste
        cambio = True
    if a.modo is not None:
        d.setdefault('calibracion', {'phi_deg': 2.79, 'escala': 0.947, 'signo_giro': 1})
        d['calibracion']['usar_6dof'] = a.modo == '6dof'
        cambio = True
    if a.altura is not None:
        d.setdefault('calibracion', {'phi_deg': 2.79, 'escala': 0.947, 'signo_giro': 1})
        d['calibracion']['ajuste_altura_mm'] = a.altura
        cambio = True
    if a.radial is not None:
        d.setdefault('calibracion', {'phi_deg': 2.79, 'escala': 0.947, 'signo_giro': 1})
        d['calibracion']['ajuste_radial_mm'] = a.radial
        cambio = True
    if cambio:
        json.dump(d, open(ruta, 'w'), indent=2, ensure_ascii=False)
        print(f'guardado {ruta}')

    p, cal = d.get('puntos', {}), d.get('calibracion', {})
    print(f'\n== E{n}')
    print('puntos enseñados :', {k: (len(v) if isinstance(v, list) else 'ok') for k, v in p.items()})
    cu = p.get('cuna', {})
    print('pose de la cuna  :', cu.get('pose1'), '(m, m, °)')
    print('2.a muestra cuna :', 'sí' if 'cuna_b' in p else 'no')
    print('ajuste de la base:', cal.get('ajuste_base_deg', 0.0), '°  (de lado a lado)')
    print('ajuste radial    :', cal.get('ajuste_radial_mm', 0.0), 'mm (+ lejos del brazo, - hacia el brazo)')
    print('modo de la cuna  :', '6-DOF (deploy.sh usa estrategia_6dof_experimental.py)'
          if cal.get('usar_6dof') else 'normal (estrategia.py)')
    print('ajuste de altura :', cal.get('ajuste_altura_mm', 0.0), 'mm (+ más arriba, - más abajo)')
    cu = d.get('puntos', {}).get('cuna', {})
    if cu.get('angulos'):
        print('ángulos de la cuna:', cu['angulos'])
    for nombre in ('almacen', 'deposito'):
        if nombre in p:
            j1 = [round(x['angulos'][0]) for x in p[nombre] if x.get('angulos')]
            malo = [v for v in j1 if abs(v) > 160]
            print(f'base en {nombre:9}:', j1, '  <- FUERA DEL LÍMITE (±160°)' if malo else '')
    logs = sorted(glob.glob(os.path.join(AQUI, 'logs', f'E{n}_*.log')), key=os.path.getmtime)[-3:]
    for log in logs:
        lineas = [x.strip() for x in open(log) if 'cuna:' in x or 'resultado' in x or 'AVISO' in x]
        if lineas:
            print('---', os.path.basename(log))
            print('\n'.join(lineas[-6:]))


if __name__ == '__main__':
    main()
