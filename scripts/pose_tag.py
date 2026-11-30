#!/usr/bin/env python3
"""Pose de un AprilTag 36h11 respecto a la camara del carrito (solvePnP).

Usa la calibracion de config/camara.yaml (scripts/calibrar_camara.py). Siempre a
640x480: la calibracion solo vale para esa resolucion.

    python3 scripts/pose_tag.py --tamano-mm 20      # cubito de prueba (lado del cuadrado negro)
    python3 scripts/pose_tag.py --tamano-mm 60      # tag de dock del reto

Imprime ~2 veces por segundo el promedio de los ultimos cuadros:
    z   = distancia hacia adelante, de la camara al tag [cm]
    x   = desplazamiento lateral del tag (+ = el tag esta a la DERECHA de la camara) [cm]
    ang = cuanto esta girado el tag respecto a la camara (0 = de frente) [deg]
Ctrl+C para salir.
"""
import argparse
import math
import time

import cv2
import numpy as np


def leer_camara(ruta):
    d = {}
    for linea in open(ruta):
        linea = linea.split('#')[0].strip()
        if ':' in linea:
            k, v = linea.split(':', 1)
            d[k.strip()] = v.strip()
    K = np.array([[float(d['fx']), 0, float(d['cx'])], [0, float(d['fy']), float(d['cy'])], [0, 0, 1]])
    dist = np.array([float(v) for v in d['dist'].strip('[]').split(',')])
    return K, dist, int(d['ancho']), int(d['alto'])


def medir(gris, det, K, dist, lado):
    """Devuelve [(id, x, y, z, ang_deg, esquinas)] en metros, marco de la camara."""
    corners, ids, _ = det.detectMarkers(gris)
    out = []
    if ids is None:
        return out
    s = lado / 2.0
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
    for c, i in zip(corners, ids.flatten()):
        ok, rvec, tvec = cv2.solvePnP(obj, c.reshape(4, 2), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        R, _ = cv2.Rodrigues(rvec)
        n = R[:, 2]                                   # normal del tag en el marco de la camara
        ang = math.degrees(math.atan2(n[0], -n[2]))   # giro alrededor del eje vertical
        x, y, z = tvec.ravel()
        out.append((int(i), x, y, z, ang, c))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tamano-mm', type=float, required=True, help='lado del cuadrado negro del tag, en mm')
    ap.add_argument('--camara', type=int, default=0)
    ap.add_argument('--calib', default='config/camara.yaml')
    ap.add_argument('--imagen', help='usar una imagen en vez de la camara (para pruebas)')
    args = ap.parse_args()
    K, dist, ancho, alto = leer_camara(args.calib)
    params = cv2.aruco.DetectorParameters()
    # Refina las esquinas a subpixel: en pruebas el error del angulo bajo de ~10 a ~3 deg
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), params)
    lado = args.tamano_mm / 1000.0
    if args.imagen:
        for i, x, y, z, ang, _ in medir(cv2.imread(args.imagen, 0), det, K, dist, lado):
            print(f'id={i}  z={z*100:6.1f} cm  x={x*100:+6.1f} cm  ang={ang:+6.1f} deg')
        return
    cap = cv2.VideoCapture(args.camara, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, ancho)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, alto)
    hist, t_print = [], time.time()
    print('Midiendo... (Ctrl+C para salir)', flush=True)
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            if frame.shape[1] != ancho or frame.shape[0] != alto:
                raise SystemExit(f'La camara da {frame.shape[1]}x{frame.shape[0]}, la calibracion es {ancho}x{alto}')
            m = medir(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), det, K, dist, lado)
            if m:
                hist.append(m[0][:5])
                hist = hist[-10:]
            if time.time() - t_print >= 0.5:
                t_print = time.time()
                if not m:
                    print('  (no se ve el tag)', flush=True)
                    hist = []
                else:
                    a = np.array([h[1:] for h in hist])
                    x, y, z, ang = a.mean(axis=0)
                    sx, sz, sang = a[:, 0].std(), a[:, 2].std(), a[:, 3].std()
                    print(f'id={hist[-1][0]}  z={z*100:6.1f} cm  x={x*100:+6.1f} cm  ang={ang:+6.1f} deg'
                          f'   (ruido: z {sz*100:.1f} cm, x {sx*100:.1f} cm, ang {sang:.1f} deg)', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()


if __name__ == '__main__':
    main()
