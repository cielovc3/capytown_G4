#!/usr/bin/env python3
"""Evidencia de la tanda (reto, sección 9), en una carpeta por corrida: csv/tanda_<fecha>/

    sensores.csv        t, x, y, θ de odom, v, ω, aceleraciones y giro de la IMU, batería (10 Hz)
    vueltas.csv         vuelta, inicio, fin, tiempo, 4 sectores, intervenciones, válida (1 fila por vuelta)
    pits.csv            lo escribe pit.py (1 fila por parada)
    intervenciones.csv  tiempo, tipo, origen (web o juez), descripción (1 fila por intervención)
    mensajes.csv        lo escribe puente_mqtt.py (todo lo enviado y recibido por MQTT)

Horas en segundos Unix (reloj común con Race Control). Sectores: S1 = llegada a E1 -> llegada a E2,
..., S4 = llegada a E4 -> llegada de vuelta a E1. Una vuelta es válida si sus 4 pits terminaron ok.
Las intervenciones del juez no viajan por MQTT: al terminar se agregan a mano con
    python3 scripts/granprix/evidencias.py juez csv/tanda_<fecha> fisica "tocó el carrito en E3"
"""
import csv
import os
import sys
import time


class Evidencias:
    def __init__(self, carpeta=None):
        self.carpeta = carpeta or time.strftime('csv/tanda_%Y%m%d_%H%M%S')
        os.makedirs(self.carpeta, exist_ok=True)
        self._sens = self._abrir('sensores.csv', ['t', 'x', 'y', 'theta', 'v', 'w',
                                                  'ax', 'ay', 'az', 'gx', 'gy', 'gz', 'bateria_v'])
        self._vue = self._abrir('vueltas.csv', ['vuelta', 'inicio', 'fin', 'tiempo_s',
                                                's1_s', 's2_s', 's3_s', 's4_s', 'intervenciones', 'valida'])
        self._int = self._abrir('intervenciones.csv', ['t', 'tipo', 'origen', 'descripcion'])
        self.t_sens = 0.0
        self.vuelta = None          # {'n', 'llegadas': {dock: t}, 'ok': {dock: bool}}
        self.n_vuelta = 0
        self.t_int = []             # horas de las intervenciones (para contarlas por vuelta)

    def ruta(self, nombre):
        return os.path.join(self.carpeta, nombre)

    def _abrir(self, nombre, columnas):
        f = open(self.ruta(nombre), 'w', newline='')
        w = csv.writer(f)
        w.writerow(columnas)
        f.flush()
        return f, w

    @staticmethod
    def _fila(fw, valores):
        f, w = fw
        w.writerow(['' if v is None else (f'{v:.4f}' if isinstance(v, float) else v) for v in valores])
        f.flush()

    # ------------------------------------------------------------------ sensores (10 Hz)
    def sensores(self, odom, v, w, imu, bateria, ahora=None):
        ahora = time.time() if ahora is None else ahora
        if ahora - self.t_sens < 0.1:
            return
        self.t_sens = ahora
        x, y, th = odom if odom is not None else (None, None, None)
        a = imu if imu is not None else (None,) * 6
        self._fila(self._sens, [f'{ahora:.3f}', x, y, th, v, w, *a, bateria])

    # ------------------------------------------------------------------ vueltas
    def llegada(self, dock, ahora=None):
        """El carrito terminó de acoplarse en el dock (empieza su pit)."""
        ahora = time.time() if ahora is None else ahora
        if dock == 1:
            if self.vuelta is not None and len(self.vuelta['llegadas']) == 4:
                self._cerrar(ahora)                      # S4 termina al volver a E1
            self.vuelta = None
        if self.vuelta is None:
            if dock != 1:
                return                                   # aún no empezó una vuelta en E1
            self.n_vuelta += 1
            self.vuelta = {'n': self.n_vuelta, 'llegadas': {}, 'ok': {}}
        self.vuelta['llegadas'][dock] = ahora

    def pit(self, dock, ok):
        if self.vuelta is not None and dock in self.vuelta['llegadas']:
            self.vuelta['ok'][dock] = bool(ok)

    def reiniciar_vuelta(self):
        """Botón "reiniciar vuelta": la vuelta en curso se descarta (no se cuenta)."""
        if self.vuelta is not None:
            self.n_vuelta -= 1
        self.vuelta = None

    def _cerrar(self, fin):
        v = self.vuelta
        ll = v['llegadas']
        inicio = ll[1]
        marcas = [ll.get(1), ll.get(2), ll.get(3), ll.get(4), fin]
        sect = [None if a is None or b is None else b - a for a, b in zip(marcas, marcas[1:])]
        n_int = sum(1 for t in self.t_int if inicio <= t <= (fin or time.time()))
        valida = all(v['ok'].get(d, False) for d in (1, 2, 3, 4))
        self._fila(self._vue, [v['n'], f'{inicio:.3f}', '' if fin is None else f'{fin:.3f}',
                               None if fin is None else fin - inicio, *sect, n_int, int(valida)])

    # ------------------------------------------------------------------ intervenciones
    def intervencion(self, tipo, origen, descripcion, t=None):
        t = time.time() if t is None else t
        self.t_int.append(t)
        self._fila(self._int, [f'{t:.3f}', tipo, origen, descripcion])

    def cerrar(self):
        """Al terminar: deja escrita la vuelta incompleta (sin hora de fin, no válida)."""
        if self.vuelta is not None and len(self.vuelta['llegadas']) > 1:   # solo la llegada final: nada
            self.vuelta['ok'] = {}
            self._cerrar(None)
            self.vuelta = None
        for f, _ in (self._sens, self._vue, self._int):
            f.close()


def _agregar_juez(carpeta, tipo, descripcion):
    ruta = os.path.join(carpeta, 'intervenciones.csv')
    with open(ruta, 'a', newline='') as f:
        csv.writer(f).writerow([f'{time.time():.3f}', tipo, 'juez', descripcion])
    print(f'agregada a {ruta}: {tipo} (juez) {descripcion}')


if __name__ == '__main__':
    if len(sys.argv) == 5 and sys.argv[1] == 'juez':
        _agregar_juez(sys.argv[2], sys.argv[3], sys.argv[4])
    else:
        print(__doc__)
