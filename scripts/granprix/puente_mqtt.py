"""Puente MQTT del carrito (contrato GranPrix v1). Lo usa tramo.py; no depende de ROS.

  escucha  granprix/carrera/estado            fase, equipos (retenido)
           granprix/carrera/bandera           verde / roja
           granprix/eqNN/turno                autorizado (retenido)
           granprix/estacion/+/resultado      respuesta de la estación a nuestra solicitud
           granprix/eqNN/comando              botones del tablero: estop, reset, reiniciar_vuelta, iniciar
  publica  granprix/eqNN/telemetria           hasta 5 Hz (también es el latido del carrito)
           granprix/eqNN/evento               pit_ok, reintento, intervencion
           granprix/eqNN/vuelta               numero, t_inicio, t_fin, estaciones
           granprix/estacion/<n>/solicitud    equipo, dock, pose{dx,dy,dth}, pieza_trae

Reglas del reto: el carrito solo corre en fase "carrera" con su equipo en la tanda, se detiene con
bandera roja y si pierde el broker más de 1,5 s. Todo lo enviado y recibido va a csv/mensajes_<fecha>.csv.

Botones del tablero (05/12): E-STOP deja el carrito quieto (enclavado) hasta "reset" o "iniciar";
"reset" quita el E-STOP pero el carrito sigue quieto hasta "iniciar"; "reiniciar_vuelta" lo deja quieto
y pide a tramo.py volver a empezar la vuelta desde E1 (se reposiciona a mano y se pulsa "iniciar").
La intervención la publica el propio tablero en eqNN/evento: aquí no se repite.
"""
import csv
import json
import os
import threading
import time

import paho.mqtt.client as mqtt

RAIZ = 'granprix'
PERDIDA_BROKER_S = 1.5


def nuevo_cliente(nombre):
    try:                                   # paho-mqtt 2.x
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=nombre)
    except AttributeError:                 # paho-mqtt 1.x
        return mqtt.Client(client_id=nombre)


class PuenteCarro:
    def __init__(self, equipo, broker, puerto=1883, carpeta_csv='csv', exigir_carrera=True, esperar_iniciar=False,
                 ruta_mensajes=None):
        self.eq = int(equipo)
        self.pre = f'{RAIZ}/eq{self.eq:02d}'
        self.exigir_carrera = exigir_carrera
        self.fase, self.equipos, self.autorizado, self.roja = None, [], None, False
        self.conectado, self.t_desconexion = False, 0.0
        self.resultados = {}                     # estacion -> último resultado nuestro
        self.estop = False                       # E-STOP del tablero (enclavado)
        self.listo = not esperar_iniciar         # False: quieto hasta el botón "iniciar"
        self.reinicio = False                    # "reiniciar_vuelta" pendiente (lo toma tramo.py)
        self.comandos = []                       # (hora, acción) recibidas, para intervenciones
        self.al_intervenir = None                # función(ts, tipo, origen, descripcion): evidencia
        self.t_tele = 0.0
        self.lock = threading.Lock()
        os.makedirs(carpeta_csv, exist_ok=True)
        self.f = open(ruta_mensajes or time.strftime(f'{carpeta_csv}/mensajes_%Y%m%d_%H%M%S.csv'), 'w', newline='')
        self.log = csv.writer(self.f)
        self.log.writerow(['t', 'direccion', 'topico', 'contenido'])
        self.c = nuevo_cliente(f'carrito-eq{self.eq:02d}')
        self.c.on_connect = self._conectado
        self.c.on_disconnect = self._desconectado
        self.c.on_message = self._mensaje
        self.c.reconnect_delay_set(0.2, 2)
        self.c.connect_async(broker, puerto, keepalive=2)
        self.c.loop_start()

    # ------------------------------------------------------------ conexión
    def _conectado(self, c, *args):
        self.conectado = True
        c.subscribe([(f'{RAIZ}/carrera/estado', 1), (f'{RAIZ}/carrera/bandera', 1),
                     (f'{self.pre}/turno', 1), (f'{RAIZ}/estacion/+/resultado', 1),
                     (f'{self.pre}/comando', 1), (f'{self.pre}/evento', 1)])

    def _desconectado(self, *args):
        self.conectado = False
        self.t_desconexion = time.time()

    def _anotar(self, direccion, topico, contenido):
        with self.lock:
            self.log.writerow([f'{time.time():.3f}', direccion, topico, contenido])
            self.f.flush()

    def _mensaje(self, c, userdata, msg):
        texto = msg.payload.decode('utf-8', 'replace')
        self._anotar('recibido', msg.topic, texto)
        try:
            d = json.loads(texto)
        except ValueError:
            return
        if msg.topic == f'{RAIZ}/carrera/estado':
            self.fase, self.equipos = d.get('fase'), d.get('equipos') or []
            if self.fase == 'roja':
                self.roja = True
            elif self.fase == 'carrera':
                self.roja = False
        elif msg.topic == f'{RAIZ}/carrera/bandera':
            self.roja = d.get('bandera') == 'roja'
        elif msg.topic == f'{self.pre}/turno':
            self.autorizado = bool(d.get('autorizado'))
        elif msg.topic == f'{self.pre}/evento' and d.get('tipo') == 'intervencion':
            if self.al_intervenir is not None:   # la declara el tablero (web) u otro origen
                desc = d.get('accion') or d.get('detalle') or ''
                if not d.get('declarada', True):
                    desc += ' (no declarada)'
                self.al_intervenir(d.get('ts', time.time()), d.get('subtipo') or 'web',
                                   'web' if d.get('origen') == 'tablero' else (d.get('origen') or 'web'), desc)
        elif msg.topic == f'{self.pre}/comando':
            self._comando(d)
        elif msg.topic.endswith('/resultado') and d.get('equipo') == self.eq:
            n = int(msg.topic.split('/')[2])
            self.resultados[n] = d

    def _comando(self, d):
        if d.get('equipo') not in (None, self.eq):
            return
        accion = d.get('accion')
        if accion == 'estop':
            self.estop = True
        elif accion == 'reset':
            self.estop, self.listo = False, False
        elif accion == 'iniciar':
            self.estop, self.listo = False, True
        elif accion == 'reiniciar_vuelta':
            self.listo, self.reinicio = False, True
        else:
            return
        self.comandos.append((time.time(), accion))
        print(f'  [tablero] {accion}', flush=True)

    def tomar_reinicio(self):
        """True una sola vez por cada "reiniciar_vuelta" recibido."""
        r, self.reinicio = self.reinicio, False
        return r

    def _pub(self, topico, qos=1, **campos):
        texto = json.dumps({'v': 1, 'ts': time.time(), **campos})
        self.c.publish(topico, texto, qos=qos)
        self._anotar('enviado', topico, texto)

    # ------------------------------------------------------------ consultas
    def broker_ok(self):
        return self.conectado or (time.time() - self.t_desconexion) < PERDIDA_BROKER_S and self.t_desconexion > 0

    def puede_moverse(self):
        """True si el carrito puede moverse ahora mismo."""
        if self.estop or not self.listo:
            return False
        if not self.broker_ok() or self.roja:
            return False
        if not self.exigir_carrera:
            return True
        if self.autorizado is False:
            return False
        return self.fase == 'carrera' and self.eq in self.equipos

    def motivo_parado(self):
        if self.estop:
            return 'E-STOP (tablero): esperando "reset" o "iniciar"'
        if not self.listo:
            return 'esperando el botón "iniciar" del tablero'
        if not self.broker_ok():
            return 'sin broker'
        if self.roja:
            return 'bandera roja'
        if self.exigir_carrera and not (self.fase == 'carrera' and self.eq in self.equipos):
            return f'esperando la largada (fase {self.fase}, equipos {self.equipos})'
        if self.autorizado is False:
            return 'sin turno'
        return ''

    # ------------------------------------------------------------ envíos
    def telemetria(self, **datos):
        """Hasta 5 Hz. datos: pose={x,y,th}, velocidad, w, bateria, vuelta, estado, pieza, cd, ca."""
        if time.time() - self.t_tele < 0.2:
            return
        self.t_tele = time.time()
        self._pub(f'{self.pre}/telemetria', qos=0, equipo=self.eq, **datos)

    def solicitar(self, estacion, dx, dy, dth, pieza_trae):
        self.resultados.pop(estacion, None)
        self._pub(f'{RAIZ}/estacion/{estacion}/solicitud', equipo=self.eq, dock=estacion,
                  pose={'dx': round(dx, 4), 'dy': round(dy, 4), 'dth': round(dth, 2)}, pieza_trae=pieza_trae)

    def resultado(self, estacion):
        """El resultado de la estación a nuestra última solicitud, o None si aún no llega."""
        return self.resultados.pop(estacion, None)

    def evento(self, tipo, estacion=None, subtipo=None, declarada=True):
        self._pub(f'{self.pre}/evento', equipo=self.eq, tipo=tipo, estacion=estacion,
                  subtipo=subtipo, declarada=declarada)

    def vuelta(self, numero, t_inicio, t_fin, estaciones=(1, 2, 3, 4)):
        self._pub(f'{self.pre}/vuelta', equipo=self.eq, numero=numero, t_inicio=t_inicio, t_fin=t_fin,
                  estaciones=list(estaciones))

    def cerrar(self):
        self.c.loop_stop()
        self.c.disconnect()
        self.f.close()
