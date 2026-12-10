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
TOL_POS_M, TOL_ANG_DEG = 0.10, 15.0               # algo más que el reto (4 cm, 6°): el brazo compensa
SUBIDA_MM = 50.0                                  # aproximación: 5 cm sobre cada punto
TOL_PASO_MM = 25.0      # puntos de paso (arriba): basta pasar cerca
TOL_FINO_MM = 10.0      # cuna por coordenadas (el brazo se queda ~1 cm corto lejos de la base)
TOMAR_FRAC = 1.0       # al TOMAR de la cuna: fracción del camino 'arriba'->cuna (<1 = se queda antes)
SOLTAR_FRAC = 0.6      # suelta el cubo un poco antes del fondo de la cuna (el cono lo centra)
AJUSTE_BASE_DEG = 0.0   # corrimiento fijo de la base en la cuna: + o - para ir más adelante/atrás
MAX_GIRO_BASE_DEG = 8.0  # corrección máxima de la base (J1) para la cuna
TOL_PASO_DEG = 3.0     # puntos de paso (estirado / arriba): basta pasar cerca, no esperar a clavarlo


# Modelo plano del JetCobot (hombro J2 + codo J3), ajustado el 07/12 con 6 puntos enseñados
# (error medio 7 mm): r = R0 + L2 sin(t2) + L3 sin(t2+t3), z = Z0 + L2 cos(t2) + L3 cos(t2+t3),
# con t2 = -J2 + O2, t3 = -J3 + O3. Solo se usa para mover la pinza unos mm en línea recta.
L2_MM, L3_MM, O2_DEG, O3_DEG = 109.9, 93.5, 5.5, 2.4


def mover_radial(ang, dr_mm, dz_mm=0.0, avisar=True):
    """Ángulos que llevan la pinza dr_mm más lejos (+) o más cerca (-) de la base y dz_mm más
    arriba (+) o más abajo (-), con la misma inclinación (J4 compensa lo que giran J2 y J3)."""
    q = list(ang)
    obj_r = obj_z = None
    for _ in range(12):                                   # Newton en 2D con pasos de a lo más 5°
        t2, t3 = math.radians(-q[1] + O2_DEG), math.radians(-q[2] + O3_DEG)
        r = L2_MM * math.sin(t2) + L3_MM * math.sin(t2 + t3)
        z = L2_MM * math.cos(t2) + L3_MM * math.cos(t2 + t3)
        if obj_r is None:
            obj_r, obj_z = r + dr_mm, z + dz_mm
        a, b = L2_MM * math.cos(t2) + L3_MM * math.cos(t2 + t3), L3_MM * math.cos(t2 + t3)
        c, d = -L2_MM * math.sin(t2) - L3_MM * math.sin(t2 + t3), -L3_MM * math.sin(t2 + t3)
        det = a * d - b * c
        if abs(det) < 1e-6:
            return list(ang)                              # brazo estirado: no se toca
        er, ez = obj_r - r, obj_z - z
        if math.hypot(er, ez) < 0.2:
            break
        dt2, dt3 = (d * er - b * ez) / det, (-c * er + a * ez) / det
        k = min(1.0, math.radians(5) / max(abs(dt2), abs(dt3), 1e-9))
        q[1] -= math.degrees(dt2 * k)
        q[2] -= math.degrees(dt3 * k)
    else:
        if avisar:
            print(f'  AVISO: no pude mover la pinza (radial {dr_mm:+.0f} mm, altura {dz_mm:+.0f} mm); sigo sin moverla')
        return list(ang)
    q[3] = ang[3] - ((q[1] - ang[1]) + (q[2] - ang[2]))  # J2+J3+J4 constante: pinza igual de vertical
    return q


def normalizar_cm(datos):
    """07/12: varias cunas se enseñaron con la pose en CENTÍMETROS (1.7 en vez de 0.017).
    Si dx o dy pasan de 0,3 m se toman como cm: se pasan a metros y se recalcula la cuna nominal.
    Devuelve True si cambió algo (para guardarlo)."""
    from geometria import desplazamiento_brazo
    p = datos.get('puntos', {})
    cambio = False
    cu = p.get('cuna')
    if cu and cu.get('pose1') and cu.get('coords_pose1'):
        dx, dy, dth = cu['pose1']
        if abs(dx) > 0.3 or abs(dy) > 0.3:
            dx, dy = dx / 100.0, dy / 100.0
            cal = datos.get('calibracion') or {'phi_deg': 0.0, 'signo_giro': 1}
            ax, ay = desplazamiento_brazo(dx, dy, dth, cal.get('phi_deg', 0.0))
            c = list(cu['coords_pose1'])
            c[0] -= ax
            c[1] -= ay
            c[5] -= cal.get('signo_giro', 1) * dth
            cu['pose1'], cu['coords'] = [dx, dy, dth], c
            print(f'  AVISO: la cuna se enseñó con la pose en cm; corregida a metros {cu["pose1"]}')
            cambio = True
    b = p.get('cuna_b')
    if b and b.get('pose') and (abs(b['pose'][0]) > 0.3 or abs(b['pose'][1]) > 0.3):
        b['pose'] = [b['pose'][0] / 100.0, b['pose'][1] / 100.0, b['pose'][2]]
        cambio = True
    return cambio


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
        normalizar_cm(self.p)
        self.ajuste = float(self.cal.get('ajuste_base_deg', AJUSTE_BASE_DEG))   # propio de cada brazo
        self.radial = float(self.cal.get('ajuste_radial_mm', 0.0))             # propio de cada brazo
        self.altura = float(self.cal.get('ajuste_altura_mm', 0.0))             # propio de cada brazo
        if self.ajuste or self.radial or self.altura:
            print(f'  E{estacion}: ajuste en la cuna: base {self.ajuste:+.1f}°, radial {self.radial:+.0f} mm, '
                  f'altura {self.altura:+.0f} mm')
        self.i_almacen = 0          # siguiente pieza del almacén (bandeja con varias)
        self.i_deposito = 0
        self.pendiente_deposito = False   # E4: pieza en la pinza aún por depositar
        self.en_mano = False        # E1: ya tiene la pieza nueva en la pinza (pre-agarre)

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
            return v[indice % len(v)]
        return v

    @staticmethod
    def _arriba(c):
        return [c[0], c[1], c[2] + SUBIDA_MM] + list(c[3:])

    def _bajar(self, p):
        """Punto fijo enseñado (dict): repite sus ángulos, que es exacto.
        Cuna compensada (lista de coords): no hay ángulos, va por coordenadas."""
        if isinstance(p, dict) and p.get('angulos'):
            self.b.ir_angulos(p['angulos'], self.vel)
        else:
            self.b.ir_coords(self._coords(p), self.vel, lineal=True, tolerancia=TOL_FINO_MM)

    @staticmethod
    def _coords(p):
        return p['coords'] if isinstance(p, dict) else p

    def _tomar(self, p):
        """Abre, va sobre el punto, baja, cierra y sube."""
        arriba = self._arriba(self._coords(p))
        self.b.abrir()
        self.b.ir_coords(arriba, self.vel, tolerancia=TOL_PASO_MM)
        self._bajar(p)
        self.b.cerrar()
        self.b.ir_coords(arriba, self.vel, lineal=True, tolerancia=TOL_PASO_MM)

    def _dejar(self, p):
        arriba = self._arriba(self._coords(p))
        self.b.ir_coords(arriba, self.vel, tolerancia=TOL_PASO_MM)
        self._bajar(p)
        self.b.abrir()
        self.b.ir_coords(arriba, self.vel, lineal=True, tolerancia=TOL_PASO_MM)

    # ---------------------------------------------- cuna por ÁNGULOS (04/12)
    # En la zona de la cuna el brazo rechaza los movimientos por coordenadas (ni se mueve),
    # así que se va con los ángulos enseñados y se compensa la pose del carrito girando la
    # base (J1): el desvío del carrito corre la cuna casi de costado respecto al brazo.
    @staticmethod
    def _j6_cerca(q, ref):
        """Misma pose con la muñeca girada ±180° si así queda más cerca de ref (pinza simétrica)."""
        q = list(q)
        k = min((-180, 0, 180), key=lambda k: abs(q[5] + k - ref))
        q[5] += k
        return q

    def _cuna_angulos(self, pose):
        cu = self.p['puntos']['cuna']
        if not cu.get('angulos') or not cu.get('coords_pose1'):
            return None                                  # puntos viejos/simulados: por coordenadas
        dx, dy, dth = pose
        ang_a = list(cu['angulos'])
        arr = self.p['puntos'].get('cuna_arriba')
        arr_a = list(arr['angulos']) if arr and arr.get('angulos') else None
        pose_ref = list(cu['pose1'])
        b = self.p['puntos'].get('cuna_b')               # 2a muestra con el carrito más a un lado
        if b and abs(b['pose'][1] - pose_ref[1]) > 0.015:
            # 04/12: el corrimiento LATERAL del carrito acerca/aleja la cuna del brazo y girar la
            # base no lo corrige. Se enseñan 2 muestras (lado distinto) y se interpolan los ÁNGULOS.
            f = (dy - pose_ref[1]) / (b['pose'][1] - pose_ref[1])
            f = max(-0.5, min(1.5, f))
            ang_b = self._j6_cerca(b['angulos'], ang_a[5])
            ang_a = [x + f * (y - x) for x, y in zip(ang_a, ang_b)]
            if arr_a and b.get('arriba'):
                arr_b = self._j6_cerca(b['arriba'], arr_a[5])
                arr_a = [x + f * (y - x) for x, y in zip(arr_a, arr_b)]
            pose_ref = [pose_ref[0] + f * (b['pose'][0] - pose_ref[0]), dy,
                        pose_ref[2] + f * (b['pose'][2] - pose_ref[2])]
            print(f'  cuna: interpolo entre las 2 muestras (f={f:.2f})')
        # lo que queda (adelante/atrás y giro) se corrige girando la base
        ref = punto_cuna(cu['coords'], pose_ref, self.cal)
        obj = punto_cuna(cu['coords'], (dx, dy, dth), self.cal)
        d1 = math.degrees(math.atan2(obj[1], obj[0]) - math.atan2(ref[1], ref[0]))
        d1 = (d1 + 180) % 360 - 180
        d1 = max(-MAX_GIRO_BASE_DEG, min(MAX_GIRO_BASE_DEG, d1))
        ang_a[0] += d1 + self.ajuste
        if arr_a:
            arr_a[0] += d1 + self.ajuste
        if self.radial or self.altura:                    # aleja (+)/acerca (-) y sube (+)/baja (-) la pinza
            ang_a = mover_radial(ang_a, self.radial, self.altura)
            if arr_a:
                arr_a = mover_radial(arr_a, self.radial, self.altura, avisar=False)  # si no llega, baja desde el mismo sitio
        print(f'  cuna: base {d1:+.1f}° (radial {math.hypot(*obj[:2]) - math.hypot(*ref[:2]):+.0f} mm sin corregir)'
              + ('' if arr_a else '  [sin cuna_arriba: al salir puede arrastrar el cubo]'))
        return ang_a, arr_a

    def _alto(self, j1):
        """Brazo ESTIRADO hacia arriba, con la base girada a j1: así viaja sin chocar nada."""
        q = self.b.angulos()
        self.b.ir_angulos([j1, 0, 0, 0, 0, q[5]], self.vel, tolerancia=TOL_PASO_DEG)

    def _ir_a_cuna(self, arr):
        """Sube estirado donde está, gira SOLO la base hacia la cuna, y baja a 'cuna arriba'."""
        self._alto(self.b.angulos()[0])
        if arr:
            self._alto(arr[0])
            self.b.ir_angulos(arr, self.vel, tolerancia=TOL_PASO_DEG)

    def _salir_de_cuna(self, arr, a_home=True):
        """Sube a 'cuna arriba', se estira hacia arriba sin girar, y recién gira a HOME."""
        if arr:
            self.b.ir_angulos(arr, self.vel, tolerancia=TOL_PASO_DEG)
        self._alto(self.b.angulos()[0])
        if a_home:
            self.b.home(self.vel)

    @staticmethod
    def _cerca(arr, ang, f):
        """Ángulos a una fracción f del camino de 'arriba' a la cuna (f=1: la cuna)."""
        return [a + f * (b - a) for a, b in zip(arr, ang)] if arr else ang

    def _alinear_pinza(self, ang, arr):
        """La pinza es simétrica: girarla 180° da el mismo agarre. Elige la versión del
        giro de la muñeca (J6) más cercana a la actual, para que no dé media vuelta."""
        ref = self.b.angulos()[5]
        base = (arr or ang)[5]
        k = min((k for k in (-180, 0, 180) if abs(base + k) <= 165),
                key=lambda k: abs(base + k - ref), default=0)
        mover = lambda q: None if q is None else list(q[:5]) + [q[5] + k]   # noqa: E731
        return mover(ang), mover(arr)

    def _tomar_cuna(self, angs):
        ang, arr = self._alinear_pinza(*angs)
        self.b.abrir()
        self._ir_a_cuna(arr)
        self.b.ir_angulos(self._cerca(arr, ang, TOMAR_FRAC), min(self.vel or 30, 20))
        self.b.cerrar()
        self._salir_de_cuna(arr, a_home=False)            # sigue estirado: directo al depósito

    def _dejar_cuna(self, angs, a_home=True):
        ang, arr = self._alinear_pinza(*angs)
        self._ir_a_cuna(arr)
        self.b.ir_angulos(self._cerca(arr, ang, SOLTAR_FRAC), min(self.vel or 30, 20))  # 1-2 cm antes del fondo
        self.b.abrir()
        self._salir_de_cuna(arr)

    # ------------------------------------- depósito por ÁNGULOS (04/12)
    # Detrás del brazo (lejos de la base) las coordenadas no responden: se llega como a la
    # cuna, estirado arriba, girando solo la base, y bajando por un punto intermedio.
    FRAC_ARRIBA = 0.3

    def _dejar_por_angulos(self, p):
        q = self._j6_cerca(p['angulos'], self.b.angulos()[5])
        alto = [q[0], 0, 0, 0, 0, q[5]]
        arr = [a + self.FRAC_ARRIBA * (b - a) for a, b in zip(q, alto)]   # algo más arriba, mismo plano
        self._alto(self.b.angulos()[0])
        self._alto(q[0])
        self.b.ir_angulos(arr, self.vel, tolerancia=TOL_PASO_DEG)
        self.b.ir_angulos(q, min(self.vel or 30, 25))
        self.b.abrir()
        self.b.ir_angulos(arr, self.vel, tolerancia=TOL_PASO_DEG)
        self._alto(q[0])
        if LLEVA[self.n]:
            self.b.home(self.vel)                         # el almacén se toma desde HOME (coordenadas)

    # ------------------------------------------------ PRE-AGARRE (04/12, pit <= 10 s)
    # E1 toma la pieza del almacén ANTES de que llegue el carrito y espera estirada hacia
    # arriba, ya girada hacia la cuna. En el pit solo baja, suelta y sube.
    def preparar(self):
        cu = self.p.get('puntos', {}).get('cuna', {})
        if TRAE[self.n] is not None:                     # E2-E4: espera estirada sobre la cuna, pinza abierta
            if cu.get('angulos'):
                try:
                    self.b.abrir()
                    self._alto(cu['angulos'][0])
                    print(f'  E{self.n}: esperando al carrito sobre la cuna')
                except Exception as e:                   # noqa: BLE001
                    print(f'  E{self.n}: no pude esperar sobre la cuna ({e})')
            return
        if not LLEVA[self.n] or self.en_mano:
            return
        if not cu.get('angulos') or 'almacen' not in self.p.get('puntos', {}):
            return
        try:
            self._tomar(self._punto('almacen', self.i_almacen))
            self.i_almacen += 1
            self._alto(cu['angulos'][0])
            self.en_mano = True
            print(f'  E{self.n}: pieza {LLEVA[self.n]} en la pinza, esperando al carrito')
        except Exception as e:                               # noqa: BLE001
            print(f'  E{self.n}: no pude pre-agarrar ({e}); la tomo en el pit')
            try:
                self.b.abrir()
                self.b.home(min(self.vel or 30, 25))
            except Exception:                                # noqa: BLE001
                pass

    def _al_deposito(self):
        dep = self._punto('deposito', self.i_deposito)
        if isinstance(dep, dict) and dep.get('angulos'):
            self._dejar_por_angulos(dep)
        else:
            self._dejar(dep)
        self.i_deposito += 1

    def despues(self):
        """Tras responder al carrito: vuelve a HOME y deja lista la próxima pieza."""
        try:
            if self.pendiente_deposito:                      # E4: deja en el depósito la pieza que quitó
                self.pendiente_deposito = False
                self._al_deposito()
            self.b.home(self.vel)
        except Exception as e:                               # noqa: BLE001
            print(f'  E{self.n}: no pude volver a HOME: {e}')
            return
        self.preparar()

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
        ang = self._cuna_angulos((dx, dy, dth))
        try:
            if esperada:                                     # 1) retira la pieza del carrito
                self._tomar_cuna(ang) if ang else self._tomar(cuna)
                if LLEVA[self.n] or not ang:
                    self._al_deposito()
                else:
                    self.pendiente_deposito = True           # E4: el carrito se va YA; deposita después
            if LLEVA[self.n]:                                # 2) coloca la pieza nueva
                if not self.en_mano:
                    self._tomar(self._punto('almacen', self.i_almacen))
                    self.i_almacen += 1
                self.en_mano = False
                if ang:
                    self._dejar_cuna(ang, a_home=False)      # queda estirada arriba: el carrito ya puede irse
                else:
                    self._dejar(cuna)
                    self.b.home(self.vel)
            elif not self.pendiente_deposito:
                self.b.home(self.vel)
        except Exception as e:                               # noqa: BLE001 -- nunca dejar el brazo a medias
            self.en_mano = False
            try:
                self.b.abrir()
                self.b.home(min(self.vel or 30, 25))
            except Exception:                                # noqa: BLE001
                pass
            return ResultadoCambio(False, None, time.time() - t0, f'falla del brazo: {e}')
        return ResultadoCambio(True, LLEVA[self.n], time.time() - t0, None)   # pieza que dejó en el carrito
