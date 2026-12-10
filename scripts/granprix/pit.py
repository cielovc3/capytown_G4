#!/usr/bin/env python3
"""Logica del PIT (reto, seccion "Secuencia de un pit"), sin ROS: se prueba sola.

En cada dock, despues del acople fino:
  1. ERROR ANTES: la odometria predice donde esta el carrito en el MAPA (cuadrado de
     2 m, cruz de D1 en (0,0)). El tag dice donde esta de verdad. La diferencia es el
     error que acumulo la odometria en el tramo.
  2. RESET: la pose del mapa pasa a ser la que mide el tag (se re-ancla la odometria).
  3. Estacion (por ahora simulada: espera t_estacion) y se mide OTRA VEZ.
  4. ERROR DESPUES: prediccion tras el reset vs la nueva medida (debe ser chico).
  5. ESCALAS: entre este pit y el anterior se compara lo que midio la odometria con lo
     que paso de verdad (segun los tags):
        cd = distancia odometria / distancia real
        ca = giro ODOMETRIA / giro real, medido sobre los ultimos 4 tramos (una vuelta: asi no
             lo engana un tag girado). Corrige la PREDICCION de la odometria. Los giros NO usan
             ca: los mide el giroscopio directo (01/12: en una vuelta de ~170 s el giroscopio
             acumula ~25 deg de deriva lenta, que no afecta un giro de 6 s pero si a ca).
     y se actualizan con filtro exponencial: c <- c + alfa * (c_obs - c).
  6. Una fila por pit en csv/pits_<fecha>.csv.
"""
import csv
import math
import os
import time

ALFA = 0.3                      # filtro exponencial de cd y ca
RANGO_OBS = (0.85, 1.15)        # observaciones fuera de esto se descartan (medida mala)


def norm(a):
    return math.atan2(math.sin(a), math.cos(a))


def origen_dock(dock, lado=2.0):
    """(X, Y, psi) de la cruz del dock en el mapa. D1 en (0,0) mirando a +X; antihorario."""
    x, y, psi = 0.0, 0.0, 0.0
    for _ in range((dock - 1) % 4):
        x, y = x - lado * math.sin(psi), y + lado * math.cos(psi)   # 2 m a la izquierda
        psi += math.pi / 2
    return x, y, norm(psi)


def a_mapa(dock, dx, dy, dth_deg, lado=2.0):
    """Pose medida en el marco del dock (m, m, deg) -> pose en el mapa (m, m, rad)."""
    X, Y, psi = origen_dock(dock, lado)
    c, s = math.cos(psi), math.sin(psi)
    return X + c * dx - s * dy, Y + s * dx + c * dy, norm(psi + math.radians(dth_deg))


def promedio(medidas):
    n = len(medidas)
    return (sum(m[0] for m in medidas) / n, sum(m[1] for m in medidas) / n,
            sum(m[2] for m in medidas) / n)


class Pit:
    COLUMNAS = ['vuelta', 'dock', 't_llegada_s', 't_acople_s', 't_pit_s', 'reintentos',
                'acople_antes_cm', 'acople_despues_cm', 'acople_despues_deg',
                'odom_antes_cm', 'odom_antes_deg', 'odom_despues_cm', 'odom_despues_deg',
                'mejora_pct', 'cd_obs', 'ca_obs', 'cd', 'ca', 'pieza']

    def __init__(self, dock_inicial=1, lado=2.0, alfa=ALFA, cd=1.0, ca=1.0, ruta=None):
        self.dock0, self.lado, self.alfa = dock_inicial, lado, alfa
        self.cd, self.ca = cd, ca
        self.ancla = None        # (pose odom, pose mapa) del ultimo reset
        self.previo = None       # (pose odom, pose mapa) al cerrar el pit anterior (para escalas)
        self.vuelta = 0          # 0 = acople de salida; D2, D3, D4 y D1 de regreso son la vuelta 1
        self.dock_prev = None
        self.giros = []          # (giro medido, giro real) de cada tramo, para ca por vuelta
        self.fila = None
        self.filas = []
        self.ruta = ruta or time.strftime('csv/pits_%Y%m%d_%H%M%S.csv')
        os.makedirs(os.path.dirname(self.ruta) or '.', exist_ok=True)
        with open(self.ruta, 'w', newline='') as f:
            csv.writer(f).writerow(self.COLUMNAS)

    def predecir(self, odom):
        """Pose en el mapa segun la odometria desde el ultimo reset, corregida con cd y ca."""
        (ox, oy, oth), (mx, my, mth) = self.ancla
        rot = mth - oth
        ddx, ddy = (odom[0] - ox) / self.cd, (odom[1] - oy) / self.cd
        c, s = math.cos(rot), math.sin(rot)
        return mx + c * ddx - s * ddy, my + s * ddx + c * ddy, norm(mth + norm(odom[2] - oth) / self.ca)

    @staticmethod
    def _error(pred, real):
        return math.hypot(pred[0] - real[0], pred[1] - real[1]), math.degrees(abs(norm(pred[2] - real[2])))

    def inicio(self, t, dock, odom, acople, t_llegada):
        """Al terminar el acople: error antes y RESET con la pose medida."""
        if self.dock_prev == self.dock0:      # salio del dock inicial: empieza una vuelta nueva
            self.vuelta += 1
        self.dock_prev = dock
        real = a_mapa(dock, *acople.despues, lado=self.lado)
        e_cm = e_deg = None
        if self.ancla is not None:
            e, e_deg = self._error(self.predecir(odom), real)
            e_cm = e * 100
        self.ancla = (odom, real)                                   # RESET
        a = acople.antes
        self.fila = dict(vuelta=self.vuelta, dock=dock, t_llegada_s=t_llegada, t_acople_s=t - t_llegada,
                         t_ok=t, reintentos=acople.reintentos,
                         acople_antes_cm=math.hypot(a[0], a[1]) * 100 if a else None,
                         acople_despues_cm=math.hypot(*acople.despues[:2]) * 100,
                         acople_despues_deg=abs(acople.despues[2]),
                         odom_antes_cm=e_cm, odom_antes_deg=e_deg)

    def fin(self, t, odom, medidas, dock, despues, giro=None, pieza=None):
        """Tras la estacion: segunda medida, error despues, re-reset y escalas. Devuelve la pose (dock).
        giro = angulo acumulado del giroscopio (rad, sin sesgo) o None."""
        pose = promedio(medidas) if len(medidas) >= 3 else despues
        real = a_mapa(dock, *pose, lado=self.lado)
        e, e_deg = self._error(self.predecir(odom), real)
        self.ancla = (odom, real)                                   # re-reset con la segunda medida
        f = self.fila
        f.update(odom_despues_cm=e * 100, odom_despues_deg=e_deg, t_pit_s=t - f.pop('t_ok'))
        if f['odom_antes_cm']:
            f['mejora_pct'] = 100.0 * (1.0 - f['odom_despues_cm'] / f['odom_antes_cm'])
        if self.previo is not None:
            (pox, poy, poth), (pmx, pmy, pmth), giro_prev = self.previo
            d_odom = math.hypot(odom[0] - pox, odom[1] - poy)
            d_real = math.hypot(real[0] - pmx, real[1] - pmy)
            if d_real > 0.5:
                f['cd_obs'] = d_odom / d_real
                if RANGO_OBS[0] < f['cd_obs'] < RANGO_OBS[1]:
                    self.cd += self.alfa * (f['cd_obs'] - self.cd)
            # ca por VUELTA COMPLETA (ventana de los ultimos 4 tramos): si un tag esta algo
            # girado en la pared, un tramo parece "mas giro" y el siguiente "menos"; en 4 tramos
            # se cancela (siempre suman 360 deg). 01/12: por tramo, ca bajaba a 0.96 y achicaba
            # los giros ~4 deg -> llegaba 15-30 cm de costado y con reintentos.
            g_med = norm(odom[2] - poth)
            self.giros.append((g_med, norm(real[2] - pmth)))
            if len(self.giros) >= 4:
                med = sum(g[0] for g in self.giros[-4:])
                real4 = sum(g[1] for g in self.giros[-4:])
                if abs(real4) > math.radians(270):
                    f['ca_obs'] = med / real4
                    if RANGO_OBS[0] < f['ca_obs'] < RANGO_OBS[1]:
                        self.ca += self.alfa * (f['ca_obs'] - self.ca)
        self.previo = (odom, real, giro)
        f.update(cd=self.cd, ca=self.ca, pieza=pieza or '')
        self.filas.append(f)
        with open(self.ruta, 'a', newline='') as fh:
            csv.writer(fh).writerow(['' if f.get(c) is None else
                                     (f'{f[c]:.3f}' if isinstance(f[c], float) else f[c])
                                     for c in self.COLUMNAS])
        self.fila = None
        return pose

    def resumen(self):
        """Lineas de texto para imprimir al final."""
        out = [f'PITS ({self.ruta}):']
        fmt = lambda v, d=1: '-' if v is None else f'{v:.{d}f}'
        mejoran = total = 0
        for f in self.filas:
            out.append(f"  V{f['vuelta']} D{f['dock']}: odometria antes {fmt(f.get('odom_antes_cm'))} cm"
                       f" -> despues {fmt(f.get('odom_despues_cm'))} cm | acople {fmt(f['acople_despues_cm'])} cm"
                       f" {fmt(f['acople_despues_deg'])} deg | pit {fmt(f['t_pit_s'])} s"
                       f" (acople {fmt(f['t_acople_s'])} s) | cd {f['cd']:.3f} ca {f['ca']:.3f}")
            if f.get('odom_antes_cm') is not None:
                total += 1
                mejoran += f['odom_despues_cm'] < f['odom_antes_cm']
        if total:
            out.append(f'  Error despues < antes en {mejoran}/{total} pits ({100 * mejoran / total:.0f} %, meta >= 70 %)')
        return out
