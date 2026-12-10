#!/usr/bin/env python3
"""Tablero de pits del equipo (sección 8 del reto). Un solo archivo: servidor web + página.

No depende de ROS: solo paho-mqtt y la librería estándar. Corre igual en la Pi5 y en una laptop.

    Pi5 (carrera):  python3 scripts/granprix/tablero_pits.py --broker <IP del broker>
                    -> abrir http://<IP de la Pi>:8080
    Laptop (prueba, Race Control ya usa el 8080):
                    python scripts\\granprix\\tablero_pits.py --puerto_web 8081
                    -> abrir http://127.0.0.1:8081

Opciones: --broker (127.0.0.1)  --puerto (1883)  --equipo (4)  --puerto_web (8080)
          --video URL  (stream MJPEG de la cámara; sin URL se muestra "sin video")

Escucha granprix/# (todo el contrato). La página pide /api/estado cada 250 ms (4 Hz).

COMANDOS (lo que publica la web; el carrito debe escucharlo en tramo.py):
  granprix/eqNN/comando   QoS 1, NO retenido
    {"v": 1, "ts": <hora Unix>, "equipo": 4, "accion": "<accion>", "origen": "tablero"}
    accion = "estop"             detener YA (/cmd_vel = 0) y quedar parado (enclavado) hasta
                                 "reset" o "iniciar"
             "reset"             quitar el E-STOP y volver al estado inicial, sin moverse
             "reiniciar_vuelta"  abortar la vuelta en curso y empezarla de nuevo desde E1
             "iniciar"           empezar a correr. La web solo lo envía si llegó
                                 granprix/eqNN/turno con autorizado=true
  Cada clic publica además (es una intervención declarada, la cuenta Race Control):
  granprix/eqNN/evento    {"v":1,"ts":..,"equipo":4,"tipo":"intervencion","subtipo":"web",
                           "declarada":true,"origen":"tablero","accion":"<accion>"}

CAMPOS QUE CALCULA LA WEB (no hay que agregarlos al carrito):
  sectores E1→E2..E4→E1 = tiempo entre pit_ok consecutivos (de todos los equipos, para el morado)
  tiempo de pit         = desde la 1.ª solicitud a la estación hasta su resultado ok
  vuelta en curso       = desde la solicitud en E1; vueltas cerradas = mensajes granprix/eqNN/vuelta
  latencia              = hora de llegada - ts de la telemetría (exacta si la web corre en la Pi)
  Los tiempos (pit, vuelta en curso) y las horas de la bitácora usan la hora de LLEGADA a la web, así
  funcionan aunque los relojes de la Pi, la laptop y el Jetson no estén sincronizados. La hora se
  muestra con el reloj del navegador que mira la página.
CAMPOS OPCIONALES DE LA TELEMETRÍA (si el carrito los manda, se muestran):
  "bateria": voltios     "pit": {"dock": n, "antes_cm": x, "despues_cm": y}  (error de odometría)
"""
import argparse
import json
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import paho.mqtt.client as mqtt

RAIZ = 'granprix'
ESTACIONES = (1, 2, 3, 4)
VUELTAS_META = 4
ACCIONES = ('estop', 'reset', 'reiniciar_vuelta', 'iniciar')
T_ONLINE_CARRO = 1.5        # s sin telemetría => carrito offline
T_ONLINE_ESTACION = 3.5     # s sin latido => estación sin latido
T_AMARILLA = 8.0            # s que dura la amarilla tras un reintento


def nuevo_cliente(nombre):
    try:                                   # paho-mqtt 2.x
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=nombre)
    except AttributeError:                 # paho-mqtt 1.x
        return mqtt.Client(client_id=nombre)


class Tablero:
    """Estado del tablero, armado solo con los mensajes MQTT."""

    def __init__(self, equipo):
        self.eq = equipo
        self.pre = f'{RAIZ}/eq{equipo:02d}'
        self.lock = threading.Lock()
        self.conectado = False
        self.tanda = None
        self.fase = None
        self.equipos = []
        self.t_carrera = (0.0, 0.0)      # (t_carrera, hora local en que llegó)
        self.bandera = None              # última de granprix/carrera/bandera
        self.autorizado = None           # granprix/eqNN/turno
        self.estop = False
        self.est = {n: {'estado': None, 't': 0.0} for n in ESTACIONES}
        self.tele, self.t_tele, self.latencia = None, 0.0, None
        self.recibidos = 0
        self.t_rx = 0.0                  # hora local de llegada del mensaje en proceso
        self._nueva_tanda()

    def _nueva_tanda(self):
        self.pit_ok = {}                 # equipo -> (ts, estacion, vuelta) del último pit_ok
        self.k_vuelta = {}               # equipo -> pits en E1 (numera las vueltas)
        self.sectores = {}               # equipo -> [(vuelta, i_sector, segundos)]
        self.vueltas = []                # nuestras vueltas cerradas: (numero, segundos)
        self.vuelta_t0 = None
        self.pits = {n: self._pit_vacio() for n in ESTACIONES}
        self.bitacora = deque(maxlen=100)
        self.n_interv = 0
        self.t_reintento = 0.0

    @staticmethod
    def _pit_vacio():
        return {'t_sol': None, 't_pit': None, 't_cambio': None, 'ok': None, 'reintento': False,
                'antes': None, 'despues': None}

    def _anotar(self, ts, tipo, detalle, origen):
        """ts no se usa para la hora: se guarda la hora de llegada (ver arriba)."""
        self.bitacora.appendleft({'t_rx': self.t_rx, 'tipo': tipo, 'detalle': detalle, 'origen': origen})

    # ------------------------------------------------------------------ mensajes
    def procesar(self, topico, d, t_rx):
        with self.lock:
            self.recibidos += 1
            self.t_rx = t_rx
            p = topico.split('/')
            ts = float(d.get('ts') or t_rx)
            if topico == f'{RAIZ}/carrera/estado':
                if d.get('tanda') != self.tanda:
                    self.tanda, self.bandera = d.get('tanda'), None
                    self._nueva_tanda()
                self.fase, self.equipos = d.get('fase'), d.get('equipos') or []
                self.t_carrera = (float(d.get('t_carrera') or 0.0), t_rx)
            elif topico == f'{RAIZ}/carrera/bandera':
                self.bandera = d.get('bandera')
            elif topico == f'{self.pre}/turno':
                self.autorizado = bool(d.get('autorizado'))
            elif topico == f'{self.pre}/comando':
                if d.get('accion') == 'estop':
                    self.estop = True
                elif d.get('accion') in ('reset', 'iniciar'):
                    self.estop = False
            elif len(p) == 4 and p[1] == 'estacion' and p[2].isdigit() and int(p[2]) in ESTACIONES:
                self._estacion(int(p[2]), p[3], d, ts, t_rx)
            elif len(p) == 3 and p[1].startswith('eq') and p[1][2:].isdigit():
                equipo = int(p[1][2:])
                if p[2] == 'evento':
                    self._evento(equipo, d, ts)
                elif equipo == self.eq and p[2] == 'telemetria':
                    self._telemetria(d, ts, t_rx)
                elif equipo == self.eq and p[2] == 'vuelta':
                    t = float(d['t_fin']) - float(d['t_inicio'])
                    self.vueltas = [v for v in self.vueltas if v[0] != d.get('numero')]
                    self.vueltas.append((d.get('numero'), t))
                    self.vuelta_t0 = None
                    self._anotar(ts, 'vuelta', f"vuelta {d.get('numero')}: {t:.1f} s", 'carrito')

    def _estacion(self, n, canal, d, ts, t_rx):
        if canal == 'estado':
            self.est[n] = {'estado': d.get('estado'), 't': t_rx}
            return
        if d.get('equipo') != self.eq:
            return
        pit = self.pits[n]
        if canal == 'solicitud':
            if pit['t_sol'] is not None and pit['ok'] is not True:      # otra vez, sin éxito: reintento
                pit['reintento'], pit['ok'] = True, None
            else:
                antes, despues = pit['antes'], pit['despues']
                self.pits[n] = pit = self._pit_vacio()
                pit['antes'], pit['despues'] = antes, despues
                pit['t_sol'] = t_rx
            if n == 1 and self.vuelta_t0 is None:
                self.vuelta_t0 = t_rx                   # igual que tramo.py: E1 abre la vuelta
        elif canal == 'resultado':
            pit['ok'], pit['t_cambio'] = bool(d.get('ok')), d.get('t_cambio')
            if pit['t_sol'] is not None:
                pit['t_pit'] = t_rx - pit['t_sol']
            if not pit['ok']:
                self._anotar(ts, 'rechazo', f'E{n} no hizo el cambio', f'estación {n}')

    def _evento(self, equipo, d, ts):
        tipo, n = d.get('tipo'), d.get('estacion')
        if tipo == 'pit_ok' and n in ESTACIONES:
            if n == 1:
                self.k_vuelta[equipo] = self.k_vuelta.get(equipo, 0) + 1
            previo = self.pit_ok.get(equipo)
            if previo and n == previo[1] % 4 + 1 and ts > previo[0]:
                self.sectores.setdefault(equipo, []).append((previo[2], previo[1] - 1, ts - previo[0]))
            self.pit_ok[equipo] = (ts, n, self.k_vuelta.get(equipo, 0))
        if equipo != self.eq:
            return
        origen = 'tablero web' if d.get('origen') == 'tablero' else 'carrito'
        if tipo == 'intervencion':
            self.n_interv += 1
            extra = f" ({d['accion']})" if d.get('accion') else ''
            decl = '' if d.get('declarada', True) else ' · NO declarada'
            self._anotar(ts, 'intervención', f"{d.get('subtipo')}{extra}{decl}", origen)
        elif tipo == 'reintento':
            self.t_reintento = ts
            if n in ESTACIONES:
                self.pits[n]['reintento'] = True
            self._anotar(ts, 'reintento', f'E{n}' if n else '', origen)
        elif tipo == 'pit_ok':
            self._anotar(ts, 'pit_ok', f'E{n}', origen)

    def _telemetria(self, d, ts, t_rx):
        self.tele, self.t_tele = d, t_rx
        ms = (t_rx - ts) * 1000.0
        self.latencia = ms if self.latencia is None else 0.8 * self.latencia + 0.2 * ms
        pit = d.get('pit')
        if isinstance(pit, dict) and pit.get('dock') in ESTACIONES:
            self.pits[pit['dock']]['antes'] = pit.get('antes_cm')
            self.pits[pit['dock']]['despues'] = pit.get('despues_cm')

    # ------------------------------------------------------------------ vista
    def vista(self):
        with self.lock:
            ahora = time.time()
            tele = self.tele or {}
            carro_online = self.tele is not None and ahora - self.t_tele < T_ONLINE_CARRO
            return {
                'ahora': ahora, 'equipo': self.eq, 'conectado': self.conectado,
                'recibidos': self.recibidos,
                'carrera': self._v_carrera(ahora),
                'bandera': self._v_bandera(ahora, tele, carro_online),
                'tiempos': self._v_tiempos(ahora),
                'estaciones': [self._v_estacion(n, ahora, tele, carro_online) for n in ESTACIONES],
                'carrito': {
                    'online': carro_online, 'estado': tele.get('estado'), 'dock': tele.get('dock'),
                    'pieza': tele.get('pieza'), 'cd': tele.get('cd'), 'ca': tele.get('ca'),
                    'v': tele.get('velocidad'), 'w': tele.get('w'), 'bateria': tele.get('bateria'),
                    'pose': tele.get('pose'), 'latencia_ms': self.latencia if carro_online else None,
                    'desfase': carro_online and self.latencia is not None and abs(self.latencia) > 2000,
                    'edad_s': None if self.tele is None else ahora - self.t_tele},
                'intervenciones': {'n': self.n_interv, 'bitacora': [
                    {**b, 'edad_s': ahora - b['t_rx']} for b in list(self.bitacora)[:40]]},
                'control': {'estop': self.estop, 'autorizado': self.autorizado,
                            'puede_iniciar': bool(self.autorizado) and self.conectado},
            }

    def _v_carrera(self, ahora):
        t, t_rx = self.t_carrera
        crono = t + (ahora - t_rx) if self.fase == 'carrera' else t
        return {'tanda': self.tanda, 'fase': self.fase, 'equipos': self.equipos,
                'cronometro': crono if self.tanda else None, 'en_tanda': self.eq in self.equipos}

    def _v_bandera(self, ahora, tele, carro_online):
        if self.estop:
            return {'color': 'roja', 'motivo': 'E-STOP del tablero'}
        if self.bandera == 'roja' or self.fase == 'roja':
            return {'color': 'roja', 'motivo': 'bandera roja de Race Control'}
        if self.fase == 'fin' or len(self.vueltas) >= VUELTAS_META:
            return {'color': 'cuadros', 'motivo': 'carrera terminada'}
        pendiente = any(p['reintento'] and p['ok'] is not True for p in self.pits.values())
        if ahora - self.t_reintento < T_AMARILLA or pendiente:
            return {'color': 'amarilla', 'motivo': 'reintento en el pit'}
        if tele.get('estado') == 'FALLA' and carro_online:
            return {'color': 'amarilla', 'motivo': 'el carrito reporta FALLA'}
        if self.fase == 'carrera':
            return {'color': 'verde', 'motivo': 'en carrera'}
        return {'color': 'ninguna', 'motivo': f'fase {self.fase or "—"}: esperando la largada'}

    def _v_tiempos(self, ahora):
        mejor_tanda = [None] * 4
        for lista in self.sectores.values():
            for _, i, t in lista:
                if mejor_tanda[i] is None or t < mejor_tanda[i]:
                    mejor_tanda[i] = t
        mios = self.sectores.get(self.eq, [])
        mejor_mio = [None] * 4
        for _, i, t in mios:
            if mejor_mio[i] is None or t < mejor_mio[i]:
                mejor_mio[i] = t
        filas = {}
        for k, i, t in mios:
            color = ('morado' if t <= mejor_tanda[i] + 1e-6 else
                     'verde' if t <= mejor_mio[i] + 1e-6 else 'amarillo')
            filas.setdefault(k, [None] * 4)[i] = {'t': t, 'color': color}
        vueltas = sorted(self.vueltas, key=lambda v: v[0] or 0)
        ultima = vueltas[-1][1] if vueltas else None
        mejor = min(v[1] for v in vueltas) if vueltas else None
        en_curso = ahora - self.vuelta_t0 if self.vuelta_t0 else None
        return {
            'cerradas': len(vueltas), 'meta': VUELTAS_META,
            'actual': (self.tele or {}).get('vuelta') or len(vueltas) + (1 if en_curso else 0),
            'en_curso': en_curso, 'ultima': ultima, 'mejor': mejor,
            'delta': None if ultima is None else ultima - mejor,
            'delta_en_curso': None if en_curso is None or mejor is None else en_curso - mejor,
            'lista': [{'numero': n, 't': t} for n, t in vueltas],
            'sectores': [{'vuelta': k, 'celdas': filas[k]} for k in sorted(filas)],
            'mejor_tanda': mejor_tanda, 'mejor_mio': mejor_mio,
        }

    def _v_estacion(self, n, ahora, tele, carro_online):
        e, pit = self.est[n], self.pits[n]
        raw = e['estado']
        latido = raw is not None and ahora - e['t'] < T_ONLINE_ESTACION
        aqui = carro_online and tele.get('dock') == n
        if raw == 'OFFLINE' or (raw is not None and not latido):
            vista, nota = 'falla', 'OFFLINE' if raw == 'OFFLINE' else 'sin latido'
        elif pit['ok'] is False:
            vista, nota = 'falla', 'rechazó el cambio'
        elif raw == 'CAMBIANDO' or (aqui and tele.get('estado') == 'PIT' and pit['t_sol'] and pit['ok'] is None):
            nuestro = aqui and pit['t_sol'] is not None and pit['ok'] is None
            vista = 'intercambiando'
            nota = 'reintento' if nuestro and pit['reintento'] else '' if nuestro else 'otro equipo'
        elif pit['reintento'] and pit['ok'] is None:
            vista, nota = 'reintento', ''
        elif aqui and tele.get('estado') == 'ACOPLE':
            vista, nota = 'acoplando', ''
        else:
            vista, nota = 'libre', '' if raw else 'sin datos'
        return {'n': n, 'vista': vista, 'nota': nota, 'raw': raw, 't_pit': pit['t_pit'],
                't_cambio': pit['t_cambio'], 'reintento': pit['reintento'],
                'antes': pit['antes'], 'despues': pit['despues']}


class Servidor:
    def __init__(self, a):
        self.a = a
        self.tab = Tablero(a.equipo)
        self.c = nuevo_cliente(f'tablero-eq{a.equipo:02d}-{os.getpid()}')
        self.c.on_connect = self._conectado
        self.c.on_disconnect = self._desconectado
        self.c.on_message = self._mensaje
        self.c.reconnect_delay_set(0.5, 3)
        self.c.connect_async(a.broker, a.puerto, keepalive=10)
        self.c.loop_start()

    def _conectado(self, c, *args):
        self.tab.conectado = True
        c.subscribe(f'{RAIZ}/#', qos=1)
        print(f'[tablero] conectado al broker {self.a.broker}:{self.a.puerto}', flush=True)

    def _desconectado(self, *args):
        self.tab.conectado = False
        print('[tablero] sin broker, reintentando...', flush=True)

    def _mensaje(self, c, userdata, msg):
        try:
            d = json.loads(msg.payload.decode('utf-8', 'replace'))
        except ValueError:
            return
        if isinstance(d, dict):
            try:
                self.tab.procesar(msg.topic, d, time.time())
            except (KeyError, TypeError, ValueError) as e:      # un mensaje raro no tumba el tablero
                print(f'[tablero] ignoro {msg.topic}: {e}', flush=True)

    def comando(self, accion):
        """Publica el comando y la intervención declarada. Devuelve (código HTTP, respuesta)."""
        if accion not in ACCIONES:
            return 400, {'error': f'acción desconocida: {accion}'}
        if not self.tab.conectado:
            return 503, {'error': 'sin conexión con el broker'}
        if accion == 'iniciar' and not self.tab.autorizado:
            return 409, {'error': 'sin turno: Race Control no ha autorizado al equipo'}
        ts = time.time()
        base = {'v': 1, 'ts': ts, 'equipo': self.a.equipo}
        self.c.publish(f'{self.tab.pre}/comando', json.dumps({**base, 'accion': accion, 'origen': 'tablero'}), qos=1)
        if accion != 'iniciar':             # reto §6: pulsar «Iniciar» no es intervención (05/12)
            self.c.publish(f'{self.tab.pre}/evento', json.dumps({**base, 'tipo': 'intervencion', 'subtipo': 'web',
                                                                  'declarada': True, 'origen': 'tablero',
                                                                  'accion': accion}), qos=1)
        with self.tab.lock:                  # efecto inmediato en la pantalla (el eco lo confirma)
            if accion == 'estop':
                self.tab.estop = True
            elif accion in ('reset', 'iniciar'):
                self.tab.estop = False
        print(f'[tablero] comando {accion}', flush=True)
        return 200, {'ok': True, 'accion': accion}


def manejador(srv, pagina):
    class H(BaseHTTPRequestHandler):
        def _enviar(self, codigo, cuerpo, tipo='application/json; charset=utf-8'):
            datos = cuerpo if isinstance(cuerpo, bytes) else json.dumps(cuerpo).encode()
            self.send_response(codigo)
            self.send_header('Content-Type', tipo)
            self.send_header('Content-Length', str(len(datos)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(datos)

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                self._enviar(200, pagina, 'text/html; charset=utf-8')
            elif self.path.startswith('/api/estado'):
                self._enviar(200, srv.tab.vista())
            else:
                self._enviar(404, {'error': 'no existe'})

        def do_POST(self):
            if self.path != '/api/comando':
                return self._enviar(404, {'error': 'no existe'})
            try:
                largo = int(self.headers.get('Content-Length') or 0)
                accion = json.loads(self.rfile.read(largo) or b'{}').get('accion')
            except ValueError:
                return self._enviar(400, {'error': 'JSON inválido'})
            self._enviar(*srv.comando(accion))

        def log_message(self, *args):
            pass
    return H


PAGINA = r"""<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Pits · Equipo __EQ__</title>
<style>
:root{--bg:#0d0f14;--panel:#161a22;--borde:#262c38;--texto:#e7eaf0;--suave:#8b93a5;--rojo:#e10600;
--verde:#1fbf5a;--amarillo:#f2c200;--morado:#a54bff;--azul:#3d8bfd;--mono:ui-monospace,"Cascadia Mono",Consolas,monospace}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--texto);font:14px/1.4 system-ui,"Segoe UI",sans-serif}
header{position:sticky;top:0;z-index:10;display:flex;align-items:center;gap:16px;padding:10px 18px;
background:#0a0c10ee;border-bottom:1px solid var(--borde);backdrop-filter:blur(6px)}
header h1{font-size:17px;margin:0;letter-spacing:.5px}header h1 b{color:var(--rojo)}
.chip{font:600 12px var(--mono);padding:4px 9px;border-radius:99px;border:1px solid var(--borde);color:var(--suave)}
.chip.ok{color:var(--verde);border-color:#1fbf5a66}.chip.mal{color:#ff6b6b;border-color:#ff6b6b66}
.esp{flex:1}
#estop{background:var(--rojo);color:#fff;border:3px solid #ff8a80;border-radius:12px;font:800 20px system-ui;
letter-spacing:2px;padding:12px 26px;cursor:pointer;box-shadow:0 0 0 4px #e1060033,0 6px 18px #e1060055}
#estop:active{transform:scale(.97)}#estop.activo{animation:lat 1s infinite}
@keyframes lat{50%{box-shadow:0 0 0 10px #e1060055,0 6px 18px #e10600aa}}
main{display:grid;gap:14px;padding:14px 18px;grid-template-columns:repeat(12,1fr)}
section{background:var(--panel);border:1px solid var(--borde);border-radius:12px;padding:14px 16px;min-width:0}
section h2{margin:0 0 10px;font-size:12px;letter-spacing:1.5px;color:var(--suave);text-transform:uppercase}
.c3{grid-column:span 3}.c4{grid-column:span 4}.c5{grid-column:span 5}.c6{grid-column:span 6}.c7{grid-column:span 7}.c8{grid-column:span 8}.c9{grid-column:span 9}.c12{grid-column:span 12}
@media(max-width:1100px){.c3,.c4,.c5,.c6,.c7,.c8,.c9{grid-column:span 12}}
.btns{display:grid;gap:8px}button.ctl{font:600 14px system-ui;padding:11px;border-radius:9px;border:1px solid var(--borde);
background:#1f2530;color:var(--texto);cursor:pointer;text-align:left}button.ctl:hover:not(:disabled){border-color:var(--azul)}
button.ctl:disabled{opacity:.4;cursor:not-allowed}button.ctl.conf{background:#3a2a00;border-color:var(--amarillo);color:var(--amarillo)}
button.ctl.ini:not(:disabled){border-color:#1fbf5a88}.nota{color:var(--suave);font-size:12px;margin-top:6px}
.big{font:700 44px/1 var(--mono);letter-spacing:1px}.mid{font:600 22px var(--mono)}.peq{color:var(--suave);font-size:12px}
.kpis{display:grid;grid-template-columns:repeat(4,1fr);gap:10px;margin:12px 0}
.kpi{background:#11151c;border:1px solid var(--borde);border-radius:9px;padding:8px 10px}
.kpi .v{font:600 20px var(--mono)}.pos{color:#ff6b6b}.neg{color:var(--verde)}
table{width:100%;border-collapse:collapse;font-family:var(--mono)}th,td{padding:6px 8px;text-align:right;border-bottom:1px solid var(--borde)}
th:first-child,td:first-child{text-align:left}th{color:var(--suave);font:600 11px system-ui;text-transform:uppercase;letter-spacing:1px}
td.morado{color:#fff;background:#a54bff33;box-shadow:inset 3px 0 var(--morado)}td.verde{background:#1fbf5a26;box-shadow:inset 3px 0 var(--verde)}
td.amarillo{background:#f2c2001f;box-shadow:inset 3px 0 var(--amarillo)}
.leyenda span{display:inline-flex;align-items:center;gap:5px;margin-right:12px;font-size:12px;color:var(--suave)}
.leyenda i{width:10px;height:10px;border-radius:2px;display:inline-block}
.ests{display:grid;grid-template-columns:repeat(4,1fr);gap:10px}
.est{border:1px solid var(--borde);border-radius:10px;padding:10px;background:#11151c}
.est .n{font:700 20px var(--mono)}.badge{display:inline-block;font:700 11px system-ui;padding:3px 8px;border-radius:6px;
text-transform:uppercase;letter-spacing:.5px;margin:6px 0}
.b-libre{background:#2a3140;color:#c9d1e0}.b-acoplando{background:#3d8bfd33;color:#8ab8ff}.b-intercambiando{background:#a54bff33;color:#d3a8ff}
.b-reintento{background:#f2c20033;color:var(--amarillo)}.b-falla{background:#e1060033;color:#ff6b6b}
.est dl{display:grid;grid-template-columns:auto 1fr;gap:2px 8px;margin:4px 0 0;font-size:12px}.est dt{color:var(--suave)}.est dd{margin:0;text-align:right;font-family:var(--mono)}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.dato{background:#11151c;border:1px solid var(--borde);border-radius:9px;padding:8px 10px}.dato .v{font:600 18px var(--mono)}
#video{margin-top:10px;height:260px;background:#0a0c10 repeating-linear-gradient(45deg,#11151c 0 10px,#0d1016 10px 20px);
border:1px solid var(--borde);border-radius:9px;display:flex;align-items:center;justify-content:center;color:var(--suave);overflow:hidden}
#video img{width:100%;height:100%;object-fit:contain}
#bandera{height:150px;border-radius:10px;display:flex;align-items:center;justify-content:center;font:800 30px system-ui;letter-spacing:3px;
border:1px solid var(--borde);text-shadow:0 1px 3px #0008;transition:background .2s}
.f-verde{background:var(--verde)}.f-amarilla{background:var(--amarillo);color:#111;text-shadow:none!important}.f-roja{background:var(--rojo);animation:lat 1s infinite}
.f-cuadros{background:conic-gradient(#fff 25%,#111 0 50%,#fff 0 75%,#111 0) 0 0/36px 36px;color:#111;text-shadow:0 0 6px #fff,0 0 2px #fff!important}
.f-ninguna{background:#1f2530;color:var(--suave)}
#ninterv{font:800 64px/1 var(--mono);color:var(--amarillo)}
.log{max-height:260px;overflow:auto;margin-top:8px}.log td{font-size:12px}.log td:nth-child(2),.log td:nth-child(3){text-align:left}
.vacio{color:var(--suave);font-style:italic;padding:10px 0}
</style></head><body>
<header><h1>Tablero de pits · <b>Equipo __EQ__</b></h1>
<span id="cBroker" class="chip">broker…</span><span id="cCarro" class="chip">carrito…</span><span id="cTanda" class="chip">tanda —</span>
<span class="esp"></span><span class="peq">Esc = E-STOP</span><button id="estop" title="Detiene el carrito (cmd_vel = 0)">E-STOP</button></header>
<main>
<section class="c3"><h2>1 · Control</h2><div class="btns">
<button class="ctl ini" data-a="iniciar">▶ Iniciar carrera</button>
<button class="ctl" data-a="reset">↺ Reset carrito</button>
<button class="ctl" data-a="reiniciar_vuelta">⟲ Reiniciar vuelta</button></div>
<div class="nota" id="notaCtl"></div>
<div class="nota">Cada clic cuenta como intervención declarada (web). Los botones piden un segundo clic para confirmar; el E-STOP actúa al primer clic.</div></section>

<section class="c9"><h2>2 · Cronometraje</h2>
<div style="display:flex;gap:28px;align-items:flex-end;flex-wrap:wrap">
<div><div class="peq">Carrera</div><div class="big" id="crono">--:--.-</div></div>
<div><div class="peq">Vuelta</div><div class="big" id="nvuelta">0/4</div></div>
<div><div class="peq">Vuelta en curso</div><div class="mid" id="enCurso">—</div><div class="peq" id="deltaCurso"></div></div></div>
<div class="kpis"><div class="kpi"><div class="peq">Última</div><div class="v" id="ultima">—</div></div>
<div class="kpi"><div class="peq">Mejor</div><div class="v" id="mejor">—</div></div>
<div class="kpi"><div class="peq">Delta (última − mejor)</div><div class="v" id="delta">—</div></div>
<div class="kpi"><div class="peq">Vueltas cerradas</div><div class="v" id="cerradas">0</div></div></div>
<table><thead><tr><th>Vuelta</th><th>E1→E2</th><th>E2→E3</th><th>E3→E4</th><th>E4→E1</th></tr></thead><tbody id="sectores"></tbody>
<tfoot><tr><td class="peq">Mejor personal</td><td id="mp0"></td><td id="mp1"></td><td id="mp2"></td><td id="mp3"></td></tr>
<tr><td class="peq">Mejor de la tanda</td><td id="mt0"></td><td id="mt1"></td><td id="mt2"></td><td id="mt3"></td></tr></tfoot></table>
<div class="leyenda" style="margin-top:8px"><span><i style="background:var(--morado)"></i>mejor de la tanda</span>
<span><i style="background:var(--verde)"></i>mejor personal</span><span><i style="background:var(--amarillo)"></i>más lento</span></div></section>

<section class="c8"><h2>3 · Estaciones</h2><div class="ests" id="ests"></div>
<div class="nota">Tiempo de pit: desde la solicitud del carrito hasta el resultado de la estación. Error de odometría antes/después: lo envía el carrito en la telemetría (campo <code>pit</code>).</div></section>

<section class="c4"><h2>5 · Bandera</h2><div id="bandera" class="f-ninguna">—</div><div class="nota" id="motivo"></div></section>

<section class="c6"><h2>4 · Carrito</h2>
<div class="grid2"><div class="dato"><div class="peq">Pieza a bordo</div><div class="v" id="pieza">—</div></div>
<div class="dato"><div class="peq">Estado · dock</div><div class="v" id="estado">—</div></div>
<div class="dato"><div class="peq">Escala distancia cd</div><div class="v" id="cd">—</div></div>
<div class="dato"><div class="peq">Escala giro ca</div><div class="v" id="ca">—</div></div>
<div class="dato"><div class="peq">v (m/s)</div><div class="v" id="v">—</div></div>
<div class="dato"><div class="peq">ω (rad/s)</div><div class="v" id="w">—</div></div>
<div class="dato"><div class="peq">Batería</div><div class="v" id="bat">—</div></div>
<div class="dato"><div class="peq">Latencia</div><div class="v" id="lat">—</div></div></div>
<div id="video">__VIDEO__</div></section>

<section class="c6"><h2>6 · Intervenciones</h2>
<div style="display:flex;align-items:center;gap:16px"><div id="ninterv">0</div><div class="peq">intervenciones de esta tanda<br>(de los mensajes <code>evento</code>)</div></div>
<div class="log"><table><thead><tr><th>Hora</th><th>Tipo</th><th>Detalle</th><th>Origen</th></tr></thead><tbody id="log"></tbody></table></div></section>
</main>
<script>
const $=id=>document.getElementById(id);
const f1=(x,d=1)=>x==null?'—':Number(x).toFixed(d);
const seg=x=>x==null?'—':x.toFixed(1)+' s';
function reloj(s){if(s==null)return'--:--.-';const m=Math.floor(s/60),r=s-m*60;return String(m).padStart(2,'0')+':'+r.toFixed(1).padStart(4,'0')}
function sd(x){if(x==null)return'—';return(x>0?'+':x<0?'−':'±')+Math.abs(x).toFixed(1)+' s'}
function horaDe(edad){const d=new Date(Date.now()-edad*1000);return d.toLocaleTimeString('es-PE',{hour12:false})+'.'+Math.floor(d.getMilliseconds()/100)}
const NOMB={verde:'VERDE',amarilla:'AMARILLA',roja:'ROJA',cuadros:'CUADROS',ninguna:'—'};
let ultimo=null,pend=null,pendT=null;
async function enviar(a){
  try{const r=await fetch('/api/comando',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({accion:a})});
  const j=await r.json();$('notaCtl').textContent=r.ok?('Enviado: '+a+' (intervención registrada)'):('No enviado: '+j.error);}
  catch(e){$('notaCtl').textContent='No se pudo contactar al tablero'}
  pintar();
}
$('estop').onclick=()=>enviar('estop');
document.addEventListener('keydown',e=>{if(e.key==='Escape'){e.preventDefault();enviar('estop')}});
document.querySelectorAll('button.ctl').forEach(b=>b.onclick=()=>{
  const a=b.dataset.a;
  if(pend===b){clearTimeout(pendT);pend=null;b.classList.remove('conf');b.textContent=b.dataset.txt;enviar(a);return}
  if(pend){pend.classList.remove('conf');pend.textContent=pend.dataset.txt}
  b.dataset.txt=b.dataset.txt||b.textContent;pend=b;b.classList.add('conf');b.textContent='¿Confirmar? clic otra vez';
  pendT=setTimeout(()=>{b.classList.remove('conf');b.textContent=b.dataset.txt;pend=null},3000);
});
function chip(el,ok,txt){el.textContent=txt;el.className='chip '+(ok?'ok':'mal')}
function pintar(){
  const s=ultimo;if(!s)return;
  chip($('cBroker'),s.conectado,s.conectado?'broker conectado':'sin broker');
  const c=s.carrito;chip($('cCarro'),c.online,c.online?'carrito en línea':'carrito sin señal');
  $('cTanda').textContent=s.carrera.tanda?('tanda '+s.carrera.tanda+' · '+s.carrera.fase+(s.carrera.en_tanda?'':' · sin el equipo')):'sin tanda';
  $('estop').classList.toggle('activo',s.control.estop);
  const ini=document.querySelector('[data-a=iniciar]');ini.disabled=!s.control.puede_iniciar;
  ini.title=s.control.puede_iniciar?'':'Solo con turno de Race Control';
  if(!s.control.puede_iniciar&&pend===ini){ini.classList.remove('conf');ini.textContent=ini.dataset.txt;pend=null}
  const t=s.tiempos;
  $('crono').textContent=reloj(s.carrera.cronometro);
  $('nvuelta').textContent=Math.min(t.actual||0,t.meta)+'/'+t.meta;
  $('enCurso').textContent=t.en_curso==null?'—':reloj(t.en_curso);
  $('deltaCurso').textContent=t.delta_en_curso==null?'':'vs mejor: '+sd(t.delta_en_curso);
  $('ultima').textContent=seg(t.ultima);$('mejor').textContent=seg(t.mejor);
  $('delta').textContent=sd(t.delta);$('delta').className='v '+(t.delta>0?'pos':t.delta===0?'neg':'');
  $('cerradas').textContent=t.cerradas;
  $('sectores').innerHTML=t.sectores.length?t.sectores.map(r=>'<tr><td>V'+r.vuelta+'</td>'+r.celdas.map(x=>x?'<td class="'+x.color+'">'+x.t.toFixed(1)+'</td>':'<td>—</td>').join('')+'</tr>').join('')
    :'<tr><td colspan="5" class="vacio">Sin sectores todavía (se miden entre pit_ok consecutivos)</td></tr>';
  for(let i=0;i<4;i++){$('mp'+i).textContent=seg(t.mejor_mio[i]);$('mt'+i).textContent=seg(t.mejor_tanda[i])}
  $('ests').innerHTML=s.estaciones.map(e=>'<div class="est"><div class="n">E'+e.n+'</div><span class="badge b-'+e.vista+'">'+e.vista+'</span>'
    +(e.nota?' <span class="peq">'+e.nota+'</span>':'')+'<dl><dt>estado</dt><dd>'+(e.raw||'—')+'</dd><dt>pit</dt><dd>'+seg(e.t_pit)+'</dd>'
    +'<dt>cambio</dt><dd>'+seg(e.t_cambio)+'</dd><dt>error antes</dt><dd>'+(e.antes==null?'—':f1(e.antes)+' cm')+'</dd>'
    +'<dt>error después</dt><dd>'+(e.despues==null?'—':f1(e.despues)+' cm')+'</dd></dl></div>').join('');
  const b=s.bandera;$('bandera').className='f-'+b.color;$('bandera').textContent=NOMB[b.color];$('motivo').textContent=b.motivo;
  $('pieza').textContent=c.pieza==null?(c.edad_s==null?'—':'vacío'):c.pieza;
  $('estado').textContent=(c.estado||'—')+(c.dock?' · D'+c.dock:'');
  $('cd').textContent=f1(c.cd,3);$('ca').textContent=f1(c.ca,3);$('v').textContent=f1(c.v,2);$('w').textContent=f1(c.w,2);
  $('bat').textContent=c.bateria==null?'sin dato':f1(c.bateria,1)+' V';
  $('lat').textContent=c.latencia_ms==null?'—':c.desfase?('relojes desfasados '+(c.latencia_ms/1000).toFixed(0)+' s'):Math.round(c.latencia_ms)+' ms';
  $('ninterv').textContent=s.intervenciones.n;
  const L=s.intervenciones.bitacora;
  $('log').innerHTML=L.length?L.map(x=>'<tr><td>'+horaDe(x.edad_s)+'</td><td>'+x.tipo+'</td><td>'+x.detalle+'</td><td>'+x.origen+'</td></tr>').join('')
    :'<tr><td colspan="4" class="vacio">Sin eventos en esta tanda</td></tr>';
}
async function ciclo(){
  try{const r=await fetch('/api/estado',{cache:'no-store'});ultimo=await r.json();pintar()}
  catch(e){chip($('cBroker'),false,'tablero sin respuesta')}
  setTimeout(ciclo,250);
}
ciclo();
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser(description='Tablero de pits del equipo (web + MQTT, sin ROS)')
    ap.add_argument('--broker', default='127.0.0.1', help='IP del broker (en Windows usar 127.0.0.1, no localhost)')
    ap.add_argument('--puerto', type=int, default=1883)
    ap.add_argument('--equipo', type=int, default=4)
    ap.add_argument('--puerto_web', type=int, default=8080)
    ap.add_argument('--host', default='0.0.0.0', help='0.0.0.0 = accesible desde otras PCs de la red')
    ap.add_argument('--video', default='', help='URL del video en vivo (MJPEG), p. ej. http://10.42.0.1:6500/stream')
    a = ap.parse_args()
    video = (f'<img src="{a.video}" alt="video en vivo">' if a.video
             else 'sin video (usa --video URL)')
    pagina = PAGINA.replace('__EQ__', f'{a.equipo:02d}').replace('__VIDEO__', video).encode('utf-8')
    srv = Servidor(a)
    http = ThreadingHTTPServer((a.host, a.puerto_web), manejador(srv, pagina))
    print(f'[tablero] equipo {a.equipo:02d} · abre http://127.0.0.1:{a.puerto_web} '
          f'(o http://<IP de esta máquina>:{a.puerto_web})', flush=True)
    try:
        http.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.c.loop_stop()
        srv.c.disconnect()


if __name__ == '__main__':
    main()
