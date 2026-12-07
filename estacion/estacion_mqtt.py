#!/usr/bin/env python3
"""Estación por MQTT (contrato GranPrix v1). Corre en el Jetson de cada brazo.

    python3 estacion_mqtt.py --estacion 1 --broker 192.168.50.10
    python3 estacion_mqtt.py --estacion 2 --broker localhost --simulado    # sin brazo (pruebas)
    python3 estacion_mqtt.py --todas --broker localhost                  # E1..E4 simuladas a la vez

Tópicos:
  escucha  granprix/estacion/<n>/turno      {equipo}           quién tiene el turno (retenido)
           granprix/estacion/<n>/solicitud  {equipo, dock, pose{dx,dy,dth}, pieza_trae}
           granprix/carrera/bandera         {bandera}          roja = no se mueve
  publica  granprix/estacion/<n>/estado     {estado}           LIBRE/ESPERANDO/CAMBIANDO/LISTA/OFFLINE
                                                               (cada 1 s = latido; Last Will = OFFLINE)
           granprix/estacion/<n>/resultado  {equipo, ok, pieza_dejo, t_cambio}

Reglas: solo atiende al equipo con turno; una solicitud a la vez; con bandera roja no mueve el brazo
(responde ok=false). El cambio lo hace EstrategiaDeCambio.cambiar(pose, pieza_trae).
"""
import argparse
import json
import queue
import threading
import time

import paho.mqtt.client as mqtt

from brazo import Brazo, BrazoSimulado
from estrategia import PUNTOS_SIMULADOS, TRAE, EstrategiaDeCambio

RAIZ = 'granprix'


def nuevo_cliente(nombre):
    try:                                   # paho-mqtt 2.x
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=nombre)
    except AttributeError:                 # paho-mqtt 1.x
        return mqtt.Client(client_id=nombre)


class EstacionMQTT:
    def __init__(self, n, estrategia, broker, puerto=1883):
        self.n, self.e = n, estrategia
        self.forzar, self.pieza_forzada = False, None   # prueba --rol: la pieza que "trae" según el rol
        self.t_estado = f'{RAIZ}/estacion/{n}/estado'
        self.turno = None              # equipo con turno (None = nadie)
        self.roja = False
        self.estado = 'LIBRE'
        self.cola = queue.Queue(maxsize=1)
        self.c = nuevo_cliente(f'estacion{n}-g4')
        self.c.will_set(self.t_estado, self._json(estado='OFFLINE'), qos=1, retain=True)
        self.c.on_connect = self._conectado
        self.c.on_message = self._mensaje
        self.c.connect(broker, puerto, keepalive=5)

    @staticmethod
    def _json(**k):
        return json.dumps({'v': 1, 'ts': time.time(), **k})

    def _publicar_estado(self, estado=None):
        if estado:
            self.estado = estado
        self.c.publish(self.t_estado, self._json(estado=self.estado), qos=1, retain=True)

    def _conectado(self, c, *args):
        c.subscribe([(f'{RAIZ}/estacion/{self.n}/turno', 1), (f'{RAIZ}/estacion/{self.n}/solicitud', 1),
                     (f'{RAIZ}/carrera/bandera', 1)])
        self._publicar_estado()
        print(f'[E{self.n}] conectada al broker')

    def _mensaje(self, c, userdata, msg):
        try:
            d = json.loads(msg.payload)
        except ValueError:
            return
        if msg.topic.endswith('/turno'):
            self.turno = d.get('equipo')
            self._publicar_estado('ESPERANDO' if self.turno else 'LIBRE')
            print(f'[E{self.n}] turno: equipo {self.turno}')
        elif msg.topic.endswith('/bandera'):
            self.roja = d.get('bandera') == 'roja'
        elif msg.topic.endswith('/solicitud'):
            try:
                self.cola.put_nowait(d)        # si ya hay un cambio en curso, se rechaza
            except queue.Full:
                self._responder(d.get('equipo'), False, None, 0.0, 'estación ocupada')

    def _responder(self, equipo, ok, pieza, t, error=None):
        self.c.publish(f'{RAIZ}/estacion/{self.n}/resultado',
                       self._json(equipo=equipo, ok=ok, pieza_dejo=pieza, t_cambio=round(t, 2)), qos=1)
        print(f'[E{self.n}] resultado equipo {equipo}: ok={ok} pieza={pieza} t={t:.1f}s {error or ""}')

    def _latido(self):
        while True:                      # en su propio hilo: sigue latiendo aunque el brazo esté moviéndose
            self._publicar_estado()
            time.sleep(1.0)

    def atender(self):
        """Bucle principal: un cambio a la vez (el latido corre aparte)."""
        self.c.loop_start()
        threading.Thread(target=self._latido, daemon=True).start()
        self.e.preparar()                    # E1: toma la primera pieza antes de que llegue el carrito
        while True:
            try:
                d = self.cola.get(timeout=0.2)
            except queue.Empty:
                continue
            equipo = d.get('equipo')
            if self.turno is not None and equipo != self.turno:
                self._responder(equipo, False, None, 0.0, f'sin turno (turno: {self.turno})')
                continue
            if self.roja:
                self._responder(equipo, False, None, 0.0, 'bandera roja')
                continue
            p = d.get('pose') or {}
            self._publicar_estado('CAMBIANDO')
            trae = self.pieza_forzada if self.forzar else d.get('pieza_trae')
            r = self.e.cambiar((p.get('dx', 0.0), p.get('dy', 0.0), p.get('dth', 0.0)), trae)
            self._responder(equipo, r.ok, r.pieza_dejo if r.ok else None, r.t_cambio, r.error)
            self._publicar_estado('LISTA' if r.ok else 'ESPERANDO')
            self.e.despues()                 # vuelve a HOME y (E1) toma la próxima pieza


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--estacion', type=int, choices=[1, 2, 3, 4])
    ap.add_argument('--todas', action='store_true', help='las 4 estaciones simuladas en un solo proceso (pruebas)')
    ap.add_argument('--simuladas', type=int, nargs='+', choices=[1, 2, 3, 4],
                    help='estas estaciones simuladas en un solo proceso (ej. --simuladas 2 3 4)')
    ap.add_argument('--rol', type=int, choices=[1, 2, 3, 4], default=None,
                    help='PRUEBA: atiende el pit de --estacion pero se comporta como la estación ROL '
                         '(ej. --estacion 1 --rol 2: en D1 hace de E2, quita A y pone B)')
    ap.add_argument('--broker', default='localhost')
    ap.add_argument('--puerto', type=int, default=1883)
    ap.add_argument('--simulado', action='store_true', help='sin brazo: BrazoSimulado (para probar)')
    ap.add_argument('--puntos', default=None, help='archivo de puntos (por defecto puntos_E<n>.json)')
    ap.add_argument('--velocidad', type=int, default=30)
    ap.add_argument('--puerto_brazo', default=None, help='por defecto el primer /dev/ttyUSB*')
    a = ap.parse_args()
    if a.todas or a.simuladas:       # simuladas, cada una en su hilo
        for n in (a.simuladas or (1, 2, 3, 4)):
            b = BrazoSimulado()
            b.demora = 0.3
            est = EstacionMQTT(n, EstrategiaDeCambio(b, n, a.puntos or PUNTOS_SIMULADOS), a.broker, a.puerto)
            threading.Thread(target=est.atender, daemon=True).start()
        while True:
            time.sleep(1)
    if a.estacion is None:
        ap.error('falta --estacion (o --todas)')
    brazo = BrazoSimulado() if a.simulado else Brazo(a.puerto_brazo, velocidad=a.velocidad)
    puntos = a.puntos
    if a.simulado:
        brazo.demora = 0.3      # ~5 s por cambio, parecido al real
        puntos = puntos or PUNTOS_SIMULADOS
    rol = a.rol or a.estacion
    e = EstrategiaDeCambio(brazo, rol, puntos, velocidad=a.velocidad)
    est = EstacionMQTT(a.estacion, e, a.broker, a.puerto)
    if a.rol:                       # --rol fuerza la pieza que "trae" (pruebas sin vuelta completa)
        est.forzar, est.pieza_forzada = True, TRAE[rol]
        print(f'[E{a.estacion}] PRUEBA: hace de E{rol} (supone que el carrito trae {TRAE[rol]})')
    est.atender()


if __name__ == '__main__':
    main()
