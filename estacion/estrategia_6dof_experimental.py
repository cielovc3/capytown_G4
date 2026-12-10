#!/usr/bin/env python3
"""
================================================================================
  AVISO IMPORTANTE — VERSIÓN EXPERIMENTAL (CREADA EN SIMULADOR · 08/12/2026)
  *** AÚN NO PROBADA EN EL BRAZO JETCOBOT FÍSICO REAL ***
================================================================================

Módulo EXPERIMENTAL de cinemática 6-DOF + compensación automática de `dy`
(`auto-dy`) para las estaciones JetCobot del equipo CapyTown G4.

NO reemplaza ni modifica `estrategia.py`, `estacion_mqtt.py` ni `deploy.sh`.
Si no se invoca explícitamente este archivo, las 4 estaciones siguen usando el
código estable anterior al 100 %.

Por qué existe este archivo (hallazgos del 08/12 con ángulos reales de E3):
  1. En `estrategia.py` (commit a7200b5), `mover_radial()` usa un modelo plano 2D
     (L2=109.9, L3=93.5, error medio 7 mm) e ignora el offset lateral real de la
     muñeca del myCobot 280 (`d4 = 64.59 mm`). Al pedir `--radial`, la pinza se
     corre en diagonal (~32 % lateral).
  2. Si el objetivo supera el círculo 2D de 203.4 mm (o no converge en 12 pasos),
     `mover_radial()` descarta todo y devuelve los ángulos originales (0 mm). En
     E3 (`cuna=[112.85, -64.68, 62.84, -87.89, 9.22, -42.27]`):
       - `cuna_arriba` falla en silencio (`avisar=False`) desde `--radial 20`,
         haciendo retroceder el punto de soltar (`SOLTAR_FRAC=0.6`) 8.7 mm.
       - `cuna` resetea a 0 mm desde `--radial 38` (incluyendo `--radial 50`).
       - `--altura +10` achica el círculo 2D y empeora aún más el alcance.
  3. `_cuna_angulos()` solo compensa `dx` girando `J1`; el error lateral `dy` del
     carrito se calcula pero queda "sin corregir".

Qué cambia esta versión experimental (solo Python estándar `math`, sin numpy):
  * Cinemática directa 6-DOF DH del myCobot 280 / JetCobot calibrada contra los
    8 puntos reales de `evidencias/2026-12-04/puntos_E2.json` (error medio 0.18 mm,
    máximo 0.31 mm): d1=131.13, a2=-110.41, a3=-96.17, d4=64.59, d5=72.95, d6=48.64.
  * Solver inverso 6-DOF por mínimos cuadrados amortiguados (Damped Least Squares):
      - Compensa `d4` automáticamente con `J1` (avance recto sin deriva lateral).
      - Prioriza 4x la altura `Z` para no bajar hacia el fondo de la cuna.
      - Nunca resetea a 0 mm en el borde del espacio de trabajo: se detiene en el
        alcance máximo seguro respetando límites de servo.
  * `auto-dy` opcional (con tope de seguridad `MAX_AUTO_DY_MM = 30.0 mm`, apagable
    al instante con `--sin_autody` o `G4_AUTO_DY=0`).
  * Inclinación opcional de muñeca `J4` (`--pitch`, por defecto 0.0°, máx 10.0°)
    para ganar alcance extra si un brazo quedó muy corto.
  * Corrige `_dejar_cuna(..., a_home=False)` para respetar `a_home` al salir de
    la cuna (en `estrategia.py` L294 no se reenviaba `a_home`).

Cómo probarlo de forma segura y cómo volver atrás en 5 segundos:
  1. Prueba EN SECO (NO mueve el brazo, solo imprime ángulos y mm):
       python3 estrategia_6dof_experimental.py --seco --estacion 3
  2. Prueba MQTT en E3 SIN `auto-dy` primero (velocidad baja para observar):
       python3 estrategia_6dof_experimental.py --mqtt --estacion 3 --rol 3 \\
           --broker 172.51.1.8 --velocidad 30 --sin_autody
  3. Prueba MQTT con `auto-dy` activado (velocidad 50):
       python3 estrategia_6dof_experimental.py --mqtt --estacion 3 --rol 3 \\
           --broker 172.51.1.8 --velocidad 50
  4. Desactivar y VOLVER AL CÓDIGO ORIGINAL en cualquier momento:
       Ctrl+C  y luego  bash deploy.sh 3 172.51.1.8 50
       (o pasar `--modo_original` a este mismo script).

Ver documentación detallada para el equipo y Claude en:
  estacion/README_6DOF_EXPERIMENTAL.md
"""
import argparse
import json
import math
import os
import sys

from estrategia import (
    MAX_GIRO_BASE_DEG,
    SOLTAR_FRAC,
    TRAE,
    EstrategiaDeCambio,
    mover_radial as mover_radial_original,
)
from geometria import desplazamiento_brazo, punto_cuna

# ---------------------------------------------------------------------------
# Parámetros DH estándar del myCobot 280 / JetCobot (mm)
# Calibrados el 08/12 contra los 8 pares reales (angulos, coords) de
# evidencias/2026-12-04/puntos_E2.json -> error medio 0.181 mm, máx 0.311 mm.
# ---------------------------------------------------------------------------
DH_D1 = 131.13
DH_A2 = -110.41
DH_A3 = -96.17
DH_D4 = 64.59
DH_D5 = 72.95
DH_D6 = 48.64

# Distancia de la brida (`get_coords`) al centro de agarre del cubo de 25 mm.
# (almacén en piso: Z_brida ~113 mm, centro cubo ~12.5 mm -> ~100 mm).
GRIPPER_CENTER_MM = 100.0

# Límites conservadores de articulaciones del JetCobot (grados)
LIM_J1 = 165.0
LIM_J234 = 155.0
LIM_PITCH_EXTRA_DEG = 10.0

# Tope de seguridad para auto-dy (mm). Evita saltos grandes si un tag mide mal.
MAX_AUTO_DY_MM = 30.0
MAX_AUTO_DX_MM = 25.0


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _matmul4(A, B):
    return [
        [
            A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j] + A[i][3] * B[3][j]
            for j in range(4)
        ]
        for i in range(4)
    ]


def _dh_mat(theta, d, a, alpha):
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ]


def fk_6dof(q_deg, gripper_mm=GRIPPER_CENTER_MM):
    """Cinemática directa 6-DOF del JetCobot.

    Devuelve dict con:
      - 'brida': (x, y, z) en mm (equivale a `get_coords()[:3]` con ~0.18 mm err)
      - 'pinza': (x, y, z) en mm del centro de agarre de los dedos
      - 'tilt_deg': inclinación del eje de la pinza respecto a la vertical (°)
    """
    q = [math.radians(a) for a in q_deg]
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for th, d, a, al in (
        (q[0], DH_D1, 0.0, math.pi / 2.0),
        (q[1] - math.pi / 2.0, 0.0, DH_A2, 0.0),
        (q[2], 0.0, DH_A3, 0.0),
        (q[3] - math.pi / 2.0, DH_D4, 0.0, math.pi / 2.0),
        (q[4] + math.pi / 2.0, DH_D5, 0.0, -math.pi / 2.0),
        (q[5], DH_D6, 0.0, 0.0),
    ):
        T = _matmul4(T, _dh_mat(th, d, a, al))
    fl = (T[0][3], T[1][3], T[2][3])
    zx, zy, zz = T[0][2], T[1][2], T[2][2]
    grip = (fl[0] + zx * gripper_mm, fl[1] + zy * gripper_mm, fl[2] + zz * gripper_mm)
    tilt = math.degrees(math.acos(_clamp(-zz, -1.0, 1.0)))
    return {'brida': fl, 'pinza': grip, 'tilt_deg': tilt}


def _solve_3x3(A, b):
    """Resuelve sistema lineal 3x3 por regla de Cramer (sin numpy)."""
    def det(m):
        return (
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        )

    D = det(A)
    if abs(D) < 1e-10:
        return None
    out = []
    for col in range(3):
        m = [[b[r] if c == col else A[r][c] for c in range(3)] for r in range(3)]
        out.append(det(m) / D)
    return out


def mover_6dof(ang, dx_mm=0.0, dy_mm=0.0, dz_mm=0.0, pitch_extra_deg=0.0,
               peso_z=4.0, avisar=True):
    """Desplaza el centro de la pinza en (dx_mm, dy_mm, dz_mm) en el marco del brazo.

    - +dx_mm: hacia el tag (derecha mirando desde atrás del brazo).
    - +dy_mm: más lejos del brazo / hacia el centro del carrito (radial).
    - +dz_mm: más arriba (+Z).
    - pitch_extra_deg: inclinación extra en J4 (0° = misma verticalidad enseñada;
      hasta +10° regala alcance extra si el brazo está muy cerca del tope).
    - peso_z: prioriza conservar la altura Z para evitar bajar contra la cuna.

    A diferencia de `mover_radial()` de `estrategia.py`:
      * Compensa automáticamente `d4 = 64.59 mm` con J1 (sin deriva lateral).
      * Nunca resetea a 0 mm si el objetivo roza el límite físico: devuelve la
        solución alcanzable más cercana dentro de los límites de servo.

    Devuelve `(angulos_nuevos, ok_exacto, error_mm)`.
    """
    pitch_extra_deg = _clamp(float(pitch_extra_deg), 0.0, LIM_PITCH_EXTRA_DEG)
    inicio = fk_6dof(ang)['pinza']
    objetivo = (inicio[0] + dx_mm, inicio[1] + dy_mm, inicio[2] + dz_mm)

    q = list(ang)
    pitch_obj = (ang[1] + ang[2] + ang[3]) + pitch_extra_deg
    q[3] = _clamp(pitch_obj - q[1] - q[2], -LIM_J234, LIM_J234)

    eps = 0.05
    lam = 2.0
    for _ in range(45):
        actual = fk_6dof(q)['pinza']
        ex = objetivo[0] - actual[0]
        ey = objetivo[1] - actual[1]
        ez = objetivo[2] - actual[2]
        err_real = math.sqrt(ex * ex + ey * ey + ez * ez)
        if err_real < 0.25:
            return q, True, err_real

        err_w = (ex, ey, ez * peso_z)
        J = [[0.0, 0.0, 0.0] for _ in range(3)]
        for k in range(3):
            qp = list(q)
            qp[k] += eps
            if k in (1, 2):
                qp[3] = pitch_obj - qp[1] - qp[2]
            gp = fk_6dof(qp)['pinza']
            J[0][k] = (gp[0] - actual[0]) / eps
            J[1][k] = (gp[1] - actual[1]) / eps
            J[2][k] = ((gp[2] - actual[2]) / eps) * peso_z

        A = [
            [
                J[0][i] * J[0][j] + J[1][i] * J[1][j] + J[2][i] * J[2][j] + (lam if i == j else 0.0)
                for j in range(3)
            ]
            for i in range(3)
        ]
        b = [J[0][i] * err_w[0] + J[1][i] * err_w[1] + J[2][i] * err_w[2] for i in range(3)]
        dq = _solve_3x3(A, b)
        if dq is None:
            break
        paso_max = max(abs(dq[0]), abs(dq[1]), abs(dq[2]), 1e-9)
        escala = 6.0 / paso_max if paso_max > 6.0 else 1.0
        q[0] = _clamp(q[0] + dq[0] * escala, -LIM_J1, LIM_J1)
        q[1] = _clamp(q[1] + dq[1] * escala, -LIM_J234, LIM_J234)
        q[2] = _clamp(q[2] + dq[2] * escala, -LIM_J234, LIM_J234)
        q[3] = _clamp(pitch_obj - q[1] - q[2], -LIM_J234, LIM_J234)

    fin = fk_6dof(q)['pinza']
    err_final = math.dist(objetivo, fin)
    ok = err_final < 2.0
    if not ok and avisar:
        print(
            f'  [6DOF-EXP] AVISO: objetivo cerca del límite físico '
            f'(faltan {err_final:.1f} mm; mantengo alcance máximo sin resetear)'
        )
    return q, ok, err_final


class Estrategia6DOFExperimental(EstrategiaDeCambio):
    """Subclase EXPERIMENTAL de `EstrategiaDeCambio` (ver cabecera del archivo).

    Interruptores de seguridad (para desactivar o volver atrás en 1 segundo):
      - usar_6dof=False    -> vuelve exactamente a `mover_radial()` original de estrategia.py
      - auto_dy=False      -> usa 6-DOF solo para los ajustes fijos de diagnostico.py
                              (no compensa automáticamente el `dy` medido por el AprilTag)
      - max_autody_mm=30.0 -> tope de seguridad del desplazamiento automático en `dy`
      - pitch_extra_deg=0  -> inclinación extra en muñeca J4 (0° por defecto, máx 10°)
    """

    def __init__(self, brazo, estacion, archivo_puntos=None, velocidad=None,
                 usar_6dof=None, auto_dy=None, pitch_extra_deg=None,
                 max_autody_mm=MAX_AUTO_DY_MM):
        super().__init__(brazo, estacion, archivo_puntos=archivo_puntos, velocidad=velocidad)

        # Prioridad: argumento explícito > variable de entorno > calibración JSON > defecto
        self.usar_6dof = self._leer_bool(
            usar_6dof, 'G4_USAR_6DOF', self.cal.get('usar_6dof', True)
        )
        self.auto_dy = self._leer_bool(
            auto_dy, 'G4_AUTO_DY', self.cal.get('auto_dy', True)
        )
        if pitch_extra_deg is not None:
            self.pitch_extra = _clamp(float(pitch_extra_deg), 0.0, LIM_PITCH_EXTRA_DEG)
        else:
            env_p = os.environ.get('G4_PITCH_EXTRA_DEG')
            raw_p = float(env_p) if env_p is not None else float(self.cal.get('pitch_extra_deg', 0.0))
            self.pitch_extra = _clamp(raw_p, 0.0, LIM_PITCH_EXTRA_DEG)
        self.max_autody_mm = float(max_autody_mm)

        modo_txt = '6-DOF EXPERIMENTAL' if self.usar_6dof else 'ORIGINAL 2D (fallback)'
        print(
            f'  [6DOF-EXP] *** VERSIÓN EXPERIMENTAL DE SIMULADOR (NO PROBADA EN HARDWARE) ***\n'
            f'  [6DOF-EXP] E{estacion}: modo={modo_txt} | auto_dy={self.auto_dy} '
            f'(tope ±{self.max_autody_mm:.0f} mm) | pitch_extra={self.pitch_extra:.1f}°'
        )

    @staticmethod
    def _leer_bool(arg, env_name, default):
        if arg is not None:
            return bool(arg)
        v = os.environ.get(env_name)
        if v is not None:
            return v.strip().lower() in ('1', 'true', 'si', 'sí', 'yes', 'on')
        return bool(default)

    def _cuna_angulos(self, pose):
        """Reemplaza el cálculo de ángulos de la cuna con 6-DOF + auto-dy opcional.

        Si `self.usar_6dof` es False, delega 100 % al método original sin cambios.
        """
        if not self.usar_6dof:
            return super()._cuna_angulos(pose)

        cu = self.p['puntos']['cuna']
        if not cu.get('angulos') or not cu.get('coords_pose1'):
            return None

        dx, dy, dth = pose
        ang_base = list(cu['angulos'])
        arr = self.p['puntos'].get('cuna_arriba')
        arr_base = list(arr['angulos']) if arr and arr.get('angulos') else None
        pose_ref = list(cu['pose1'])

        # Si existe una 2.ª muestra (cuna_b), conserva compatibilidad con interpolación
        b = self.p['puntos'].get('cuna_b')
        interpolado = False
        if b and abs(b['pose'][1] - pose_ref[1]) > 0.015:
            f = _clamp((dy - pose_ref[1]) / (b['pose'][1] - pose_ref[1]), -0.5, 1.5)
            ang_b = self._j6_cerca(b['angulos'], ang_base[5])
            ang_base = [x + f * (y - x) for x, y in zip(ang_base, ang_b)]
            if arr_base and b.get('arriba'):
                arr_b = self._j6_cerca(b['arriba'], arr_base[5])
                arr_base = [x + f * (y - x) for x, y in zip(arr_base, arr_b)]
            pose_ref = [
                pose_ref[0] + f * (b['pose'][0] - pose_ref[0]),
                dy,
                pose_ref[2] + f * (b['pose'][2] - pose_ref[2]),
            ]
            interpolado = True
            print(f'  [6DOF-EXP] cuna: interpolo entre las 2 muestras (f={f:.2f})')

        # 1) Compensación de base J1 por pose del carrito (igual que estrategia.py)
        ref = punto_cuna(cu['coords'], pose_ref, self.cal)
        obj = punto_cuna(cu['coords'], (dx, dy, dth), self.cal)
        d1 = math.degrees(math.atan2(obj[1], obj[0]) - math.atan2(ref[1], ref[0]))
        d1 = (d1 + 180.0) % 360.0 - 180.0
        d1 = _clamp(d1, -MAX_GIRO_BASE_DEG, MAX_GIRO_BASE_DEG)

        ang_solo_d1 = list(ang_base)
        ang_solo_d1[0] += d1

        ang_a = list(ang_base)
        ang_a[0] += d1 + self.ajuste
        arr_a = list(arr_base) if arr_base else None
        if arr_a:
            arr_a[0] += d1 + self.ajuste

        # 2) Calcular desplazamiento cartesiano (dX, dY) residual del carrito respecto a pose_ref
        phi = self.cal.get('phi_deg', 0.0)
        ax_ref, ay_ref = desplazamiento_brazo(pose_ref[0], pose_ref[1], pose_ref[2], phi)
        ax_now, ay_now = desplazamiento_brazo(dx, dy, dth, phi)

        g_ref = fk_6dof(ang_base)['pinza']
        g_d1 = fk_6dof(ang_solo_d1)['pinza']
        res_x = (ax_now - ax_ref) - (g_d1[0] - g_ref[0])
        res_y = (ay_now - ay_ref) - (g_d1[1] - g_ref[1])

        auto_x = 0.0
        auto_y = 0.0
        if self.auto_dy and not interpolado:
            auto_x = _clamp(res_x, -MAX_AUTO_DX_MM, MAX_AUTO_DX_MM)
            auto_y = _clamp(res_y, -self.max_autody_mm, self.max_autody_mm)

        total_x = auto_x
        total_y = self.radial + auto_y
        total_z = self.altura

        # 3) Aplicar solver 6-DOF a `cuna` y `cuna_arriba` (sin deriva lateral por d4)
        ok_c = ok_a = True
        if abs(total_x) > 0.2 or abs(total_y) > 0.2 or abs(total_z) > 0.2 or self.pitch_extra > 0.1:
            ang_a, ok_c, _ = mover_6dof(
                ang_a, total_x, total_y, total_z,
                pitch_extra_deg=self.pitch_extra, avisar=True,
            )
            if arr_a:
                arr_a, ok_a, _ = mover_6dof(
                    arr_a, total_x, total_y, total_z,
                    pitch_extra_deg=self.pitch_extra, avisar=False,
                )

        print(
            f'  [6DOF-EXP] cuna: base {d1:+.1f}° (aj {self.ajuste:+.1f}°) | '
            f'radial {self.radial:+.0f} + auto_dy {auto_y:+.1f} = {total_y:+.1f} mm | '
            f'alt {total_z:+.0f} mm | IK cuna={"OK" if ok_c else "LIM"} '
            f'arriba={"OK" if ok_a else "LIM"}'
        )
        return ang_a, arr_a

    def _dejar_cuna(self, angs, a_home=True):
        """Igual que EstrategiaDeCambio._dejar_cuna, pero respetando `a_home`
        (en estrategia.py L294 no se reenviaba `a_home` a `_salir_de_cuna`)."""
        ang, arr = self._alinear_pinza(*angs)
        self._ir_a_cuna(arr)
        self.b.ir_angulos(self._cerca(arr, ang, SOLTAR_FRAC), min(self.vel or 30, 20))
        self.b.abrir()
        self._salir_de_cuna(arr, a_home=a_home)


# ---------------------------------------------------------------------------
# Utilidad CLI: prueba en seco (--seco), prueba directa (--probar) o MQTT (--mqtt)
# ---------------------------------------------------------------------------
def _prueba_en_seco(estacion, ruta_puntos, pose, radial_override, altura_override,
                    ajuste_override, auto_dy, pitch_extra):
    """Compara el algoritmo original 2D vs 6-DOF experimental SIN mover el brazo."""
    from brazo import BrazoSimulado

    ruta = ruta_puntos or os.path.join(
        os.path.dirname(os.path.abspath(__file__)), f'puntos_E{estacion}.json'
    )
    if not os.path.exists(ruta):
        sys.exit(f'No existe {ruta}. Pasa --puntos <archivo.json> o córrelo en la Jetson de E{estacion}.')

    with open(ruta, encoding='utf-8') as f:
        datos = json.load(f)
    cal = datos.setdefault('calibracion', {'phi_deg': 2.79, 'escala': 0.947, 'signo_giro': 1})
    if ajuste_override is not None:
        cal['ajuste_base_deg'] = ajuste_override
    if radial_override is not None:
        cal['ajuste_radial_mm'] = radial_override
    if altura_override is not None:
        cal['ajuste_altura_mm'] = altura_override

    pose_eval = pose
    if pose_eval is None:
        p1 = datos['puntos']['cuna'].get('pose1', [0.0, 0.0, 0.0])
        dx, dy, dth = p1
        if abs(dx) > 0.3 or abs(dy) > 0.3:
            dx, dy = dx / 100.0, dy / 100.0
        pose_eval = (dx, dy, dth)

    print('=' * 74)
    print(f'PRUEBA EN SECO (SIN MOVER MOTORES) · E{estacion} · pose={pose_eval}')
    print('=' * 74)

    base_cuna = datos['puntos']['cuna']['angulos']
    g0 = fk_6dof(base_cuna)['pinza']
    print(f'Referencia enseñada cuna: q={[round(x, 1) for x in base_cuna]}')
    print(f'  pinza enseñada = ({g0[0]:+.1f}, {g0[1]:+.1f}, {g0[2]:+.1f}) mm')

    print('\n--- 1) Código ACTUAL (estrategia.py 2D) ---')
    e_old = EstrategiaDeCambio(BrazoSimulado(), estacion, archivo_puntos=json.loads(json.dumps(datos)))
    ang_old, arr_old = e_old._cuna_angulos(pose_eval)
    sol_old = EstrategiaDeCambio._cerca(arr_old, ang_old, SOLTAR_FRAC)
    gt_o, gs_o = fk_6dof(ang_old)['pinza'], fk_6dof(sol_old)['pinza']
    print(f'  TOMAR  q={[round(x, 1) for x in ang_old]} | dPinza=({gt_o[0]-g0[0]:+.1f}, {gt_o[1]-g0[1]:+.1f}, {gt_o[2]-g0[2]:+.1f}) mm')
    print(f'  SOLTAR q={[round(x, 1) for x in sol_old]} | dPinza=({gs_o[0]-g0[0]:+.1f}, {gs_o[1]-g0[1]:+.1f}, {gs_o[2]-g0[2]:+.1f}) mm')

    print('\n--- 2) Código EXPERIMENTAL (6-DOF + auto-dy) ---')
    e_new = Estrategia6DOFExperimental(
        BrazoSimulado(), estacion, archivo_puntos=json.loads(json.dumps(datos)),
        usar_6dof=True, auto_dy=auto_dy, pitch_extra_deg=pitch_extra,
    )
    ang_new, arr_new = e_new._cuna_angulos(pose_eval)
    sol_new = EstrategiaDeCambio._cerca(arr_new, ang_new, SOLTAR_FRAC)
    gt_n, gs_n = fk_6dof(ang_new)['pinza'], fk_6dof(sol_new)['pinza']
    print(f'  TOMAR  q={[round(x, 1) for x in ang_new]} | dPinza=({gt_n[0]-g0[0]:+.1f}, {gt_n[1]-g0[1]:+.1f}, {gt_n[2]-g0[2]:+.1f}) mm')
    print(f'  SOLTAR q={[round(x, 1) for x in sol_new]} | dPinza=({gs_n[0]-g0[0]:+.1f}, {gs_n[1]-g0[1]:+.1f}, {gs_n[2]-g0[2]:+.1f}) mm')
    print('\nNota: +dX = hacia el Tag, +dY = hacia el carro (radial), +dZ = hacia arriba.')


def main():
    ap = argparse.ArgumentParser(
        description='Estación EXPERIMENTAL 6-DOF + auto-dy (CapyTown G4). NO reemplaza estrategia.py.'
    )
    modo = ap.add_mutually_exclusive_group(required=True)
    modo.add_argument('--seco', action='store_true', help='Simula y compara ángulos SIN conectar ni mover el brazo')
    modo.add_argument('--mqtt', action='store_true', help='Corre la estación por MQTT usando Estrategia6DOFExperimental')
    modo.add_argument('--probar', action='store_true', help='Ejecuta 1 cambio directo (sin MQTT, como probar_cambio.py)')

    ap.add_argument('--estacion', type=int, required=True, choices=[1, 2, 3, 4])
    ap.add_argument('--rol', type=int, choices=[1, 2, 3, 4], default=None, help='Modo prueba MQTT: fuerza pieza esperada')
    ap.add_argument('--broker', default='localhost')
    ap.add_argument('--puerto', type=int, default=1883)
    ap.add_argument('--velocidad', type=int, default=30, help='Recomendado 25-30 en la 1a prueba real, luego 50')
    ap.add_argument('--puerto_brazo', default=None)
    ap.add_argument('--puntos', default=None)
    ap.add_argument('--simulado', action='store_true', help='Usa BrazoSimulado en vez del brazo físico')

    # Interruptores de seguridad / rollback rápido
    ap.add_argument('--modo_original', action='store_true', help='Desactiva 6-DOF y vuelve al mover_radial 2D original')
    ap.add_argument('--sin_autody', action='store_true', help='Desactiva la compensación automática de dy del carrito')
    ap.add_argument('--pitch', type=float, default=0.0, help='Inclinación extra de muñeca J4 en grados (0..10)')
    ap.add_argument('--max_autody', type=float, default=MAX_AUTO_DY_MM, help='Tope de seguridad para auto-dy en mm')

    # Parámetros solo para --seco / --probar
    ap.add_argument('--pose', type=float, nargs=3, default=None, metavar=('DX', 'DY', 'DTH'),
                    help='Pose del carrito (m, m, grados)')
    ap.add_argument('--ajuste', type=float, default=None, help='Solo --seco: sobreescribe ajuste_base_deg')
    ap.add_argument('--radial', type=float, default=None, help='Solo --seco: sobreescribe ajuste_radial_mm')
    ap.add_argument('--altura', type=float, default=None, help='Solo --seco: sobreescribe ajuste_altura_mm')

    a = ap.parse_args()

    if a.seco:
        _prueba_en_seco(
            a.estacion, a.puntos, tuple(a.pose) if a.pose else None,
            a.radial, a.altura, a.ajuste,
            auto_dy=not a.sin_autody, pitch_extra=a.pitch,
        )
        return

    from brazo import Brazo, BrazoSimulado

    brazo = BrazoSimulado() if a.simulado else Brazo(a.puerto_brazo, velocidad=a.velocidad)
    rol = a.rol or a.estacion
    est_strat = Estrategia6DOFExperimental(
        brazo, rol, archivo_puntos=a.puntos, velocidad=a.velocidad,
        usar_6dof=not a.modo_original,
        auto_dy=not a.sin_autody,
        pitch_extra_deg=a.pitch,
        max_autody_mm=a.max_autody,
    )

    if a.probar:
        pose = tuple(a.pose) if a.pose else (0.0, 0.0, 0.0)
        est_strat.preparar()
        r = est_strat.cambiar(pose, TRAE[rol])
        print(f'[6DOF-EXP] resultado: ok={r.ok} pieza_dejo={r.pieza_dejo} t={r.t_cambio:.2f}s err={r.error}')
        est_strat.despues()
        return

    if a.mqtt:
        from estacion_mqtt import EstacionMQTT

        srv = EstacionMQTT(a.estacion, est_strat, a.broker, a.puerto)
        if a.rol:
            srv.forzar, srv.pieza_forzada = True, TRAE[rol]
            print(f'[E{a.estacion}] PRUEBA 6-DOF: hace de E{rol} (supone que el carrito trae {TRAE[rol]})')
        srv.atender()


if __name__ == '__main__':
    main()
