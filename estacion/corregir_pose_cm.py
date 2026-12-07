#!/usr/bin/env python3
"""Corrige una cuna enseñada con la pose en CENTÍMETROS en vez de metros (07/12, E4).
Si |dx| o |dy| de pose1 pasan de 0,3 m, los divide entre 100 y recalcula la cuna nominal.
Uso (en la carpeta estacion/ de la Jetson):  python3 corregir_pose_cm.py"""
import glob
import json

from geometria import desplazamiento_brazo

for f in sorted(glob.glob('puntos_E*.json')):
    d = json.load(open(f))
    cu = d['puntos'].get('cuna')
    if not cu or 'pose1' not in cu:
        continue
    dx, dy, dth = cu['pose1']
    if abs(dx) < 0.3 and abs(dy) < 0.3:
        print(f, 'pose OK en metros:', cu['pose1'])
        continue
    dx, dy = dx / 100, dy / 100
    cal = d.get('calibracion') or {'phi_deg': 2.79, 'escala': 0.947, 'signo_giro': 1}
    ax, ay = desplazamiento_brazo(dx, dy, dth, cal['phi_deg'])
    c = list(cu['coords_pose1'])
    c[0] -= ax
    c[1] -= ay
    c[5] -= cal.get('signo_giro', 1) * dth
    cu['pose1'], cu['coords'] = [dx, dy, dth], c
    json.dump(d, open(f, 'w'), indent=2, ensure_ascii=False)
    print(f, 'corregida a metros:', cu['pose1'])
