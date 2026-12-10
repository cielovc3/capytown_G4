"""Compensa la pose del carrito: mueve el punto de la cuna segun (dx, dy, dth).

Marcos:
  * Dock: X hacia el tag (adelante del carrito acoplado), Y a la izquierda. Es el mismo
    marco en que el carrito publica su pose: dx, dy en metros, dth en grados.
  * Carrito: X adelante, Y izquierda, origen en su centro. La cuna esta en CUNA_EN_CARRO
    (reto: mensula lateral DERECHA, 11 cm del centro -> y = -0.11 m).
  * Brazo: el de get_coords (mm). phi = angulo del eje X del dock medido en el marco del
    brazo; se calibra con ensenar_puntos.py (dos poses del carrito).
"""
import math

CUNA_EN_CARRO = (0.0, -0.11)      # m


def _rot(x, y, ang):
    c, s = math.cos(ang), math.sin(ang)
    return c * x - s * y, s * x + c * y


def cuna_en_dock(dx, dy, dth_deg, cuna=CUNA_EN_CARRO):
    """Donde queda la cuna (m, marco del dock) si el carrito esta en (dx, dy, dth)."""
    cx, cy = _rot(cuna[0], cuna[1], math.radians(dth_deg))
    return dx + cx, dy + cy


def desplazamiento_brazo(dx, dy, dth_deg, phi_deg, cuna=CUNA_EN_CARRO):
    """Cuanto (mm, marco del brazo) se corre la cuna respecto a la pose nominal (0, 0, 0)."""
    x, y = cuna_en_dock(dx, dy, dth_deg, cuna)
    px, py = (x - cuna[0]) * 1000.0, (y - cuna[1]) * 1000.0
    return _rot(px, py, math.radians(phi_deg))


def punto_cuna(cuna_nominal, pose, cal):
    """Coordenadas del brazo (x, y, z, rx, ry, rz) para la cuna con el carrito en `pose`.
    pose = (dx, dy, dth). cal = {'phi_deg', 'signo_giro'}."""
    dx, dy, dth = pose
    ax, ay = desplazamiento_brazo(dx, dy, dth, cal['phi_deg'])
    p = list(cuna_nominal)
    p[0] += ax
    p[1] += ay
    p[5] += cal.get('signo_giro', 1) * dth          # la pinza gira con el carrito
    return p


def calibrar_phi(brazo0, pose0, brazo1, pose1, cuna=CUNA_EN_CARRO):
    """phi a partir de la cuna ensenada en dos poses del carrito.
    brazo0/1: coords del brazo en la cuna; pose0/1: (dx, dy, dth) que midio el carrito.
    Devuelve (phi_deg, escala, cuna_nominal) -- escala ~1 si todo cuadra."""
    d0 = cuna_en_dock(*pose0, cuna)
    d1 = cuna_en_dock(*pose1, cuna)
    vd = ((d1[0] - d0[0]) * 1000.0, (d1[1] - d0[1]) * 1000.0)
    va = (brazo1[0] - brazo0[0], brazo1[1] - brazo0[1])
    ld, la = math.hypot(*vd), math.hypot(*va)
    if ld < 10:
        raise ValueError(f'el carrito se movió muy poco entre las dos poses ({ld:.0f} mm); mínimo 20 mm')
    phi = math.degrees(math.atan2(va[1], va[0]) - math.atan2(vd[1], vd[0]))
    phi = (phi + 180) % 360 - 180
    # cuna nominal: la pose 0 trasladada a (0, 0, 0)
    ex, ey = _rot((d0[0] - cuna[0]) * 1000.0, (d0[1] - cuna[1]) * 1000.0, math.radians(phi))
    nominal = list(brazo0)
    nominal[0] -= ex
    nominal[1] -= ey
    return phi, la / ld, nominal
