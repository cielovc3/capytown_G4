"""Acceso al JetCobot (pymycobot), basado en lo que funciono en el parcial del G4.

Reutiliza del parcial (Gran_Reto_JetCobot_PARCIAL):
  * MyCobot('/dev/ttyUSB0', 1000000) + power_on + set_fresh_mode(1)
  * pinza: set_gripper_value(100 = abierta, 10 = cerrada)
  * esperar a que llegue y reenviar el objetivo una vez si se detiene antes
  * velocidad nunca mayor a 50 (regla del curso)

BrazoSimulado tiene la misma interfaz y solo imprime: sirve para probar sin el brazo.
"""
import glob
import math
import subprocess
import time

VEL_MAX = 50
HOME_ANGULOS = [0, 0, 0, 0, 0, -45]
PINZA_ABIERTA, PINZA_CERRADA = 100, 10


class FalloBrazo(Exception):
    pass


def _dist3(a, b):
    return math.dist(a[:3], b[:3])


class Brazo:
    def __init__(self, puerto=None, baudios=1000000, velocidad=30):
        if not puerto:                         # cada Jetson puede tenerlo en USB0 o USB1
            puertos = sorted(glob.glob('/dev/ttyUSB*'))
            if not puertos:
                raise FalloBrazo('no hay /dev/ttyUSB*: revisa el cable USB del brazo')
            puerto = puertos[0]
        print(f'Brazo en {puerto}')
        ocupado = subprocess.run(['fuser', puerto], capture_output=True, text=True).stdout.strip()
        if ocupado:
            raise FalloBrazo(f'{puerto} lo usa el PID {ocupado}: corre bash ~/capytown_G4/estacion/apagar_todo.sh, '
                             'cierra los notebooks de Jupyter y sudo systemctl stop yahboom_app.service')
        from pymycobot.mycobot import MyCobot
        self.mc = MyCobot(puerto, baudios)
        time.sleep(0.5)
        self.mc.power_on()
        time.sleep(0.5)
        try:
            self.mc.set_fresh_mode(1)      # cada comando nuevo reemplaza al anterior
        except Exception:                  # noqa: BLE001 (firmware viejo)
            pass
        self.vel = max(5, min(int(velocidad), VEL_MAX))

    # --- lectura -------------------------------------------------------------
    def _leer(self, f, intentos=10):
        for _ in range(intentos):
            v = f()
            if isinstance(v, list) and len(v) == 6:
                return [round(float(a), 2) for a in v]
            time.sleep(0.1)
        raise FalloBrazo('el brazo no responde (revisa cable USB y energía)')

    def angulos(self):
        return self._leer(self.mc.get_angles)

    def coords(self):
        return self._leer(self.mc.get_coords)

    # --- movimiento ----------------------------------------------------------
    def ir_angulos(self, angulos, vel=None, tolerancia=3.0, tope=None):
        vel = self._vel(vel)
        self.mc.send_angles(list(angulos), vel)
        falta = lambda q: max(abs(a - b) for a, b in zip(q, angulos))   # noqa: E731
        return self._esperar(lambda: self.angulos(), falta, tolerancia, tope,
                             lambda: self.mc.send_angles(list(angulos), vel), 'ángulos')

    def ir_coords(self, coords, vel=None, lineal=False, tolerancia=5.0, tope=None):
        """lineal=True: la punta va en linea recta (para bajar/subir sobre el cubo)."""
        vel = self._vel(vel)
        modo = 1 if lineal else 0
        self.mc.send_coords(list(coords), vel, modo)
        falta = lambda c: _dist3(c, coords)   # noqa: E731
        return self._esperar(lambda: self.coords(), falta, tolerancia, tope,
                             lambda: self.mc.send_coords(list(coords), vel, modo), 'coords')

    def _esperar(self, leer, falta, tolerancia, tope, reenviar, que):
        time.sleep(0.15)
        actual = leer()
        fin = time.time() + (tope if tope else 8.0)
        previo, ultimo_avance, reenviado = actual, time.time(), False
        while time.time() < fin:
            if falta(actual) <= tolerancia:
                return actual
            if max(abs(a - b) for a, b in zip(actual, previo)) > 0.3:
                previo, ultimo_avance = actual, time.time()
            elif time.time() - ultimo_avance > 1.5:          # se quedo quieto sin llegar
                if reenviado:
                    break
                reenviar()
                reenviado, ultimo_avance = True, time.time()
            time.sleep(0.1)
            actual = leer()
        raise FalloBrazo(f'no llegó al objetivo ({que}): falta {falta(actual):.1f}')

    def _vel(self, vel):
        return max(5, min(int(vel or self.vel), VEL_MAX))

    # --- pinza y seguridad ---------------------------------------------------
    def abrir(self, espera=0.8):
        self.mc.set_gripper_value(PINZA_ABIERTA, 50)
        time.sleep(espera)

    def cerrar(self, espera=0.8):
        self.mc.set_gripper_value(PINZA_CERRADA, 50)
        time.sleep(espera)

    def valor_pinza(self):
        try:
            return self.mc.get_gripper_value()
        except Exception:                  # noqa: BLE001
            return None

    def soltar(self):
        """Suelta los motores: el brazo cae por su peso. Sostenerlo con las manos."""
        self.mc.release_all_servos()

    def bloquear(self):
        self.mc.power_on()
        time.sleep(1.0)

    def home(self, vel=None, tolerancia=3.0):
        return self.ir_angulos(HOME_ANGULOS, vel, tolerancia=tolerancia)


class BrazoSimulado:
    """Misma interfaz que Brazo; no mueve nada. Para probar la estrategia en cualquier PC."""

    def __init__(self, *a, velocidad=30, **k):
        self.vel = velocidad
        self._c = [150.0, 0.0, 250.0, -180.0, 0.0, -45.0]
        self._q = list(HOME_ANGULOS)
        self.registro = []
        self.demora = 0.0            # s por movimiento (para que la simulación tarde como el real)

    def angulos(self):
        return list(self._q)

    def coords(self):
        return list(self._c)

    def ir_angulos(self, angulos, vel=None, **k):
        time.sleep(self.demora)
        self._q = list(angulos)
        self.registro.append(('angulos', [round(a, 1) for a in angulos]))
        return self._q

    def ir_coords(self, coords, vel=None, lineal=False, **k):
        time.sleep(self.demora)
        self._c = list(coords)
        self.registro.append(('lineal' if lineal else 'coords', [round(c, 1) for c in coords]))
        return self._c

    def abrir(self, espera=0):
        self.registro.append(('pinza', 'abrir'))

    def cerrar(self, espera=0):
        self.registro.append(('pinza', 'cerrar'))

    def valor_pinza(self):
        return None

    def soltar(self):
        self.registro.append(('soltar', ''))

    def bloquear(self):
        pass

    def home(self, vel=None, tolerancia=3.0):
        return self.ir_angulos(HOME_ANGULOS, vel, tolerancia=tolerancia)
