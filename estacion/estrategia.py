"""Estrategia de cambio de pieza de la estación (G4). Un solo programa, rol por número:

    E1 (largada)  carga A          el carrito llega vacío      y sale con A
    E2 (pit 1)    cambia A por B   recibe A en la cuna         y sale con B
    E3 (pit 2)    cambia B por C   recibe B                    y sale con C
    E4 (meta)     descarga C       recibe C                    y sale vacío

cambiar(pose, pieza_trae) -> ResultadoCambio(ok, pieza_dejo, t_cambio, error)
  * pose = (dx, dy, dth) del carrito en el marco del dock (m, m, grados).
  * ok=False SIN mover el brazo si: la pieza no es la esperada, la pose está fuera de
    tolerancia o faltan puntos enseñados. Así el carrito puede reintentar.
  * Si algo falla con el brazo en movimiento: abre la pinza, vuelve a HOME y ok=False.
"""
import json
import math
import os
import time
from dataclasses import dataclass
from typing import Optional

from geometria import punto_cuna

TRAE = {1: None, 2: 'A', 3: 'B', 4: 'C'}          # lo que llega en la cuna
LLEVA = {1: 'A', 2: 'B', 3: 'C', 4: None}         # lo que debe salir en la cuna
TOL_POS_M, TOL_ANG_DEG = 0.05, 8.0                # algo más que el reto (4 cm, 6°): el brazo compensa
SUBIDA_MM = 50.0                                  # aproximación: 5 cm sobre cada punto


@dataclass
class ResultadoCambio:
    ok: bool
    pieza_dejo: Optional[str]      # la pieza que quedó en el carrito (como el simulador del curso)
    t_cambio: float
    error: Optional[str] = None


PUNTOS_SIMULADOS = {      # para probar sin brazo ni puntos enseñados (BrazoSimulado)
    'puntos': {'home': {'coords': [0, -150, 300, 180, 0, -45]},
               'cuna': {'coords': [0, -180, 120, 180, 0, -45]},
               'almacen': [{'coords': [150, 100, 80, 180, 0, -45]}],
               'deposito': [{'coords': [150, -100, 80, 180, 0, -45]}]},
    'calibracion': {'phi_deg': -90.0, 'signo_giro': 1},
}


class EstrategiaDeCambio:
    def __init__(self, brazo, estacion, archivo_puntos=None, velocidad=None):
        if estacion not in TRAE:
            raise ValueError('estación debe ser 1, 2, 3 o 4')
        self.b = brazo
        self.n = estacion
        self.vel = velocidad
        if isinstance(archivo_puntos, dict):          # puntos ya cargados (p. ej. simulación)
            self.p = archivo_puntos
        else:
            ruta = archivo_puntos or os.path.join(os.path.dirname(os.path.abspath(__file__)), f'puntos_E{estacion}.json')
            with open(ruta, encoding='utf-8') as f:
                self.p = json.load(f)
        self.cal = self.p.get('calibracion', {'phi_deg': 0.0, 'signo_giro': 1})
        self.i_almacen = 0          # siguiente pieza del almacén (bandeja con varias)
        self.i_deposito = 0

    # ------------------------------------------------------------------ util
    def _faltan(self):
        req = ['home', 'cuna']
        if LLEVA[self.n]:
            req.append('almacen')
        if TRAE[self.n]:
            req.append('deposito')
        falta = [k for k in req if k not in self.p.get('puntos', {})]
        if 'cuna' in req and 'phi_deg' not in self.cal:
            falta.append('calibracion')
        return falta

    def _punto(self, nombre, indice=0):
        v = self.p['puntos'][nombre]
        if isinstance(v, list):                      # varias posiciones (bandeja)
            return v[indice % len(v)]['coords']
        return v['coords']

    @staticmethod
    def _arriba(c):
        return [c[0], c[1], c[2] + SUBIDA_MM] + list(c[3:])

    def _tomar(self, c):
        """Abre, va sobre el punto, baja en línea recta, cierra y sube."""
        self.b.abrir()
        self.b.ir_coords(self._arriba(c), self.vel)
        self.b.ir_coords(c, self.vel, lineal=True)
        self.b.cerrar()
        self.b.ir_coords(self._arriba(c), self.vel, lineal=True)

    def _dejar(self, c):
        self.b.ir_coords(self._arriba(c), self.vel)
        self.b.ir_coords(c, self.vel, lineal=True)
        self.b.abrir()
        self.b.ir_coords(self._arriba(c), self.vel, lineal=True)

    # -------------------------------------------------------------- principal
    def cambiar(self, pose, pieza_trae):
        t0 = time.time()
        dx, dy, dth = pose
        esperada = TRAE[self.n]
        if pieza_trae != esperada:
            return ResultadoCambio(False, None, 0.0, f'E{self.n} espera pieza {esperada}, llegó {pieza_trae}')
        if math.hypot(dx, dy) > TOL_POS_M or abs(dth) > TOL_ANG_DEG:
            return ResultadoCambio(False, None, 0.0,
                                   f'pose fuera de tolerancia ({math.hypot(dx, dy) * 100:.1f} cm, {dth:.1f}°)')
        falta = self._faltan()
        if falta:
            return ResultadoCambio(False, None, 0.0, f'faltan puntos enseñados: {falta}')

        cuna = punto_cuna(self.p['puntos']['cuna']['coords'], (dx, dy, dth), self.cal)
        try:
            if esperada:                                     # 1) retira la pieza del carrito
                self._tomar(cuna)
                self._dejar(self._punto('deposito', self.i_deposito))
                self.i_deposito += 1
            if LLEVA[self.n]:                                # 2) coloca la pieza nueva
                self._tomar(self._punto('almacen', self.i_almacen))
                self.i_almacen += 1
                self._dejar(cuna)
            self.b.home(self.vel)
        except Exception as e:                               # noqa: BLE001 -- nunca dejar el brazo a medias
            try:
                self.b.abrir()
                self.b.home(min(self.vel or 30, 25))
            except Exception:                                # noqa: BLE001
                pass
            return ResultadoCambio(False, None, time.time() - t0, f'falla del brazo: {e}')
        return ResultadoCambio(True, LLEVA[self.n], time.time() - t0, None)   # pieza que dejó en el carrito
