#!/usr/bin/env python3
"""Calibracion de la camara del carrito (intrinsecos y distorsion) con un tablero.

El tablero tiene 10 x 7 cuadros = 9 x 6 esquinas internas (tablero_9x6.png).
Se necesita para que solvePnP calcule bien la pose del AprilTag: la camara del
Yahboom es gran angular y deforma los bordes de la imagen.

  1) Capturar (mover el tablero frente a la camara: cerca, lejos, inclinado,
     en las esquinas de la imagen). Guarda solo las fotos donde ve el tablero:
       python3 scripts/calibrar_camara.py capturar
  2) Calcular (con el lado REAL de un cuadro, medido con regla, en mm):
       python3 scripts/calibrar_camara.py calcular --cuadro-mm 25.0
     Escribe config/camara.yaml y calib_imgs/sin_distorsion.jpg para revisar.
"""
import argparse
import glob
import math
import os
import time

import cv2
import numpy as np

ESQUINAS = (9, 6)
CARPETA = 'calib_imgs'


def capturar(args):
    os.makedirs(CARPETA, exist_ok=True)
    cap = cv2.VideoCapture(args.camara, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        raise SystemExit(f'No se pudo abrir la camara {args.camara}')
    for _ in range(10):
        cap.read()
    n = len(glob.glob(os.path.join(CARPETA, 'img_*.png')))
    ultima = None
    t_fin = time.time() + args.segundos
    print(f'Capturando hasta {args.n} fotos o {args.segundos} s. Mueve el tablero despacio.', flush=True)
    while n < args.n and time.time() < t_fin:
        ok, frame = cap.read()
        if not ok:
            continue
        gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        hay, esq = cv2.findChessboardCorners(gris, ESQUINAS, cv2.CALIB_CB_FAST_CHECK)
        if not hay:
            continue
        centro = esq.reshape(-1, 2).mean(axis=0)
        tam = cv2.norm(esq[0] - esq[-1])
        # solo guarda si el tablero se movio (posicion o tamano) respecto a la ultima foto
        if ultima is not None and cv2.norm(centro - ultima[0]) < 40 and abs(tam - ultima[1]) < 20:
            continue
        n += 1
        cv2.imwrite(os.path.join(CARPETA, f'img_{n:02d}.png'), frame)
        ultima = (centro, tam)
        print(f'  foto {n:2d}  centro=({centro[0]:.0f}, {centro[1]:.0f})', flush=True)
        time.sleep(0.6)
    cap.release()
    print(f'Listo: {n} fotos en {CARPETA}/', flush=True)


def calcular(args):
    rutas = sorted(glob.glob(os.path.join(CARPETA, 'img_*.png')))
    if len(rutas) < 10:
        raise SystemExit(f'Solo hay {len(rutas)} fotos; hacen falta al menos 10 (ideal 20).')
    objp = np.zeros((ESQUINAS[0] * ESQUINAS[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:ESQUINAS[0], 0:ESQUINAS[1]].T.reshape(-1, 2) * args.cuadro_mm / 1000.0
    pts3d, pts2d, tam = [], [], None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    for r in rutas:
        gris = cv2.imread(r, cv2.IMREAD_GRAYSCALE)
        tam = gris.shape[::-1]
        hay, esq = cv2.findChessboardCorners(gris, ESQUINAS)
        if not hay:
            print('  sin tablero:', r)
            continue
        esq = cv2.cornerSubPix(gris, esq, (11, 11), (-1, -1), crit)
        pts3d.append(objp)
        pts2d.append(esq)
    rms, K, dist, _, _ = cv2.calibrateCamera(pts3d, pts2d, tam, None, None)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    fov_h = math.degrees(2 * math.atan(tam[0] / (2 * fx)))
    print(f'Fotos usadas: {len(pts3d)} de {len(rutas)}')
    print(f'Error de reproyeccion RMS: {rms:.3f} px   (bueno si < 0.5; aceptable < 1.0)')
    print(f'fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f}  FOV horizontal={fov_h:.1f} deg')
    print('distorsion:', np.array2string(dist.ravel(), precision=4))
    os.makedirs('config', exist_ok=True)
    with open('config/camara.yaml', 'w') as f:
        f.write('# Calibracion de la camara del carrito (scripts/calibrar_camara.py)\n')
        f.write(f'# {len(pts3d)} fotos, cuadro {args.cuadro_mm} mm, RMS {rms:.3f} px\n')
        f.write(f'ancho: {tam[0]}\nalto: {tam[1]}\n')
        f.write(f'fx: {fx:.4f}\nfy: {fy:.4f}\ncx: {cx:.4f}\ncy: {cy:.4f}\n')
        f.write('dist: [' + ', '.join(f'{v:.6f}' for v in dist.ravel()) + ']\n')
    img = cv2.imread(rutas[0])
    cv2.imwrite(os.path.join(CARPETA, 'sin_distorsion.jpg'),
                np.hstack([img, cv2.undistort(img, K, dist)]))
    print('Guardado config/camara.yaml y calib_imgs/sin_distorsion.jpg (izq: original, der: corregida)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='modo', required=True)
    c = sub.add_parser('capturar')
    c.add_argument('--camara', type=int, default=0)
    c.add_argument('--n', type=int, default=20, help='fotos a guardar')
    c.add_argument('--segundos', type=float, default=90.0)
    k = sub.add_parser('calcular')
    k.add_argument('--cuadro-mm', type=float, required=True, help='lado real de un cuadro, en mm')
    args = ap.parse_args()
    capturar(args) if args.modo == 'capturar' else calcular(args)


if __name__ == '__main__':
    main()
