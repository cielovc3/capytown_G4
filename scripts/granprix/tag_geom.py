"""Geometria del AprilTag: camara -> pose del carrito en el marco del dock.

Marco del dock (lo que se manda en la solicitud del pit):
    origen  = cruz del dock (donde debe quedar el CENTRO del carrito)
    x       = hacia adelante (hacia el tag)      dx > 0: se paso de la cruz
    y       = a la izquierda                     dy > 0: quedo a la izquierda
    theta   = giro antihorario                   dth > 0: mira a la izquierda
Parametros fisicos:
    c_f     = distancia del lente de la camara al centro del carrito (hacia adelante) [m]
    z_dock  = distancia camara -> tag cuando el carrito esta en la cruz (reto: ~0.28 m)
No importa ROS: se prueba en la laptop.
"""
import math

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


def crear_detector():
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX   # angulo ~3 deg en vez de ~10
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), params)


def puntos_tag(lado):
    s = lado / 2.0
    return np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)


def detectar(gris, det, K, dist, lado):
    """[(id, rvec, tvec, esquinas)] de cada tag visto (pose del tag en el marco de la camara)."""
    corners, ids, _ = det.detectMarkers(gris)
    out = []
    if ids is None:
        return out
    obj = puntos_tag(lado)
    for c, i in zip(corners, ids.flatten()):
        # IPPE da 2 soluciones (ambiguedad de un plano visto casi de frente): se queda con la de
        # menor error de reproyeccion y descarta el cuadro si ninguna encaja (< 2 px).
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, c.reshape(4, 2), K, dist,
                                                     flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not n:
            continue
        errs = np.array(errs).ravel()
        k = int(np.argmin(errs))
        if errs[k] < 2.0 and tvecs[k].reshape(3)[2] > 0:
            out.append((int(i), rvecs[k], tvecs[k], c))
    return out


def pose_en_dock(rvec, tvec, c_f, z_dock, yaw_cam_deg=0.0):
    """Pose del CENTRO del carrito en el marco del dock: (dx, dy, dth_deg, z_cam).

    yaw_cam_deg = cuanto mira la camara a la IZQUIERDA del eje del carrito (servo no
    perfectamente centrado). Se mide una vez: carrito de frente al tag -> dth medido.
    """
    R, _ = cv2.Rodrigues(rvec)
    p = -R.T @ tvec.reshape(3)          # camara en el marco del tag (x der, y arriba, z hacia el carrito)
    eje = R.T @ np.array([0.0, 0.0, 1.0])   # hacia donde mira la camara, en el marco del tag
    th_cam = math.atan2(-eje[0], -eje[2])   # rumbo de la CAMARA: 0 = de frente al tag; + = izquierda
    th = th_cam - math.radians(yaw_cam_deg)  # rumbo del CARRITO
    # centro del carrito = camara - c_f en la direccion en que mira (en el plano del piso)
    cx = p[0] - c_f * math.sin(-th)     # componente x (derecha) del centro
    cz = p[2] + c_f * math.cos(th)      # distancia del centro al plano del tag
    dist_cruz = z_dock + c_f            # distancia tag -> cruz del dock
    dx = dist_cruz - cz                 # + = se paso hacia el tag
    dy = -cx                            # + = a la izquierda
    return dx, dy, math.degrees(th), float(tvec.reshape(3)[2])
