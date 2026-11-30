#!/usr/bin/env python3
"""Prueba aislada de giro CCW con /imu. No modifica odometria ni ganancias.
Sin --mover: comprueba IMU, sin publicar comandos. Con --mover: calibra quieto
3 s, espera 2 s y gira. SOLO ejecutar sin otros controladores/teleop activos.
Usa diferencias del header (no exige reloj absoluto sincronizado), integracion
trapezoidal y watchdog monotonic. Detiene ante timestamps invalidos o huecos.
No equivale a E-stop de hardware: si el proceso muere no puede enviar ceros.
CSV: muestras IMU y comandos, con flush por fila. Mantener para comparar.
"""
import argparse
import csv
import math
import signal
import statistics
import time
from pathlib import Path


class Giro:
    def __init__(self, now, mover=False):
        self.mover = mover
        self.state = 'CALIBRANDO'
        self.reason = ''
        self.created = now
        self.first = self.last = self.stamp = None
        self.bias_samples = []
        self.bias = self.angle = self.rate = self.command = 0.0
        self.previous_rate = None
        self.deadline = self.started = self.stopped = None
        self.check_time = now
        self.check_angle = 0.0
        self.reference = None
        self.last_tick = now

    def fail(self, reason):
        self.state, self.reason, self.command = 'FALLO', reason, 0.0

    def sample(self, stamp, gz, now):
        if self.state in ('FIN', 'FALLO', 'VERIFICADO'):
            return
        if not math.isfinite(stamp) or not math.isfinite(gz) or abs(gz) > 2.0:
            self.fail('IMU invalida o velocidad angular excesiva')
            return
        if self.stamp is not None:
            dt = stamp - self.stamp
            if not 0.0 < dt <= 0.2 or now - self.last > 0.3:
                self.fail('Timestamp IMU repetido, regresivo o hueco de datos')
                return
            # Solo comparar duraciones; el reloj del ESP32 puede estar desfasado.
            elapsed_header = stamp - self.reference[0]
            elapsed_arrival = now - self.reference[1]
            if abs(elapsed_header - elapsed_arrival) > 0.3:
                self.fail('Desfase creciente entre muestras y recepcion')
                return
        else:
            dt = 0.0
            self.first = now
            self.reference = (stamp, now)
        self.stamp, self.last = stamp, now
        if self.state == 'CALIBRANDO':
            self.bias_samples.append(gz)
            if now - self.first >= 3.0:
                if len(self.bias_samples) < 30:
                    self.fail('Muy pocas muestras para calibrar')
                elif max(abs(v) for v in self.bias_samples) > 0.08 or statistics.pstdev(self.bias_samples) > 0.02:
                    self.fail('Robot movido durante calibracion; repetir quieto')
                else:
                    self.bias = statistics.mean(self.bias_samples)
                    self.state = 'ESPERA' if self.mover else 'VERIFICADO'
                    self.deadline = now + 2.0
            return
        corrected = gz - self.bias
        if self.state in ('GIRA', 'ASENTAR'):
            if self.previous_rate is not None:
                self.angle += 0.5 * (self.previous_rate + corrected) * dt
            self.previous_rate = corrected
            self.rate = corrected
            if self.angle < math.radians(-5) or self.angle > math.radians(105):
                self.fail('Angulo fuera del intervalo esperado')

    def tick(self, now):
        dt = max(0.0, min(0.1, now - self.last_tick))
        self.last_tick = now
        if self.state in ('FIN', 'FALLO', 'VERIFICADO'):
            return 0.0
        if self.last is None:
            if now - self.created > 3.0:
                self.fail('No llega /imu')
            return 0.0
        if now - self.last > 0.3:
            self.fail('Sin IMU reciente')
            return 0.0
        if self.state == 'CALIBRANDO' and now - self.created > 8.0:
            self.fail('Calibracion excedio el plazo')
            return 0.0
        if self.state == 'ESPERA' and now >= self.deadline:
            self.state, self.started = 'GIRA', now
            self.angle = 0.0
            self.previous_rate = None
            self.check_time, self.check_angle = now, 0.0
        if self.state == 'GIRA':
            if now - self.started > 20.0:
                self.fail('Giro excedio 20 segundos')
                return 0.0
            # Frenado a 89 grados medidos; el angulo final incluye el asentamiento.
            if self.angle >= math.radians(89.0):
                self.state, self.stopped, self.command = 'ASENTAR', now, 0.0
                return 0.0
            if now - self.check_time >= 3.0:
                if self.angle - self.check_angle < math.radians(0.5):
                    self.fail('Sin avance angular suficiente durante 3 segundos')
                    return 0.0
                self.check_time, self.check_angle = now, self.angle
            desired = 0.35 if self.angle < math.radians(75) else 0.15
            self.command += max(-0.4 * dt, min(0.4 * dt, desired - self.command))
            return self.command
        if self.state == 'ASENTAR' and now - self.stopped >= 1.0:
            self.state = 'FIN'
        return 0.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mover', action='store_true', help='Autoriza UN giro tras 3 s quieto y 2 s de espera')
    args = parser.parse_args()
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import Twist

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('giro_imu_prueba')
    pub = node.create_publisher(Twist, '/cmd_vel', 10) if args.mover else None
    engine = Giro(time.monotonic(), args.mover)
    Path('csv').mkdir(exist_ok=True)
    path = Path('csv') / ('giro_imu_' + time.strftime('%Y%m%d_%H%M%S') + '_' + str(time.time_ns()) + '.csv')
    f = path.open('x', newline='')
    writer = csv.writer(f)
    writer.writerow(['t_monotonic', 't_header', 'gz_raw', 'bias', 'angulo_deg', 'w_cmd', 'estado', 'motivo'])
    def record(gz=''):
        writer.writerow([time.monotonic(), engine.stamp, gz, engine.bias, math.degrees(engine.angle), engine.command, engine.state, engine.reason])
        f.flush()
    def receive(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        engine.sample(stamp, msg.angular_velocity.z, time.monotonic())
        record(msg.angular_velocity.z)
    sub = node.create_subscription(Imu, '/imu', receive, qos_profile_sensor_data)
    def timer():
        if pub is not None and node.count_publishers('/cmd_vel') > 1:
            engine.fail('Otro publicador activo en /cmd_vel: cerrar controladores y teleop')
        w = engine.tick(time.monotonic())
        if pub is not None:
            msg = Twist()
            msg.angular.z = w
            pub.publish(msg)
        record()
    timer_handle = node.create_timer(0.04, timer)
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    previous = None
    print('QUIETO 3 segundos. ' + ('MOVIMIENTO ACTIVADO: luego espera 2 s y gira.' if args.mover else 'SOLO VERIFICACION: no publica /cmd_vel.'), flush=True)
    print('CSV:', path, flush=True)
    try:
        while rclpy.ok() and engine.state not in ('FIN', 'FALLO', 'VERIFICADO'):
            rclpy.spin_once(node, timeout_sec=0.04)
            if engine.state != previous:
                print(engine.state, 'sesgo=', round(engine.bias, 6), engine.reason, flush=True)
                previous = engine.state
    except KeyboardInterrupt:
        engine.fail('Interrumpido por usuario')
    except Exception as exc:
        engine.fail('Excepcion: ' + str(exc))
        raise
    finally:
        engine.command = 0.0
        try:
            if pub is not None and rclpy.ok():
                for _ in range(10):
                    pub.publish(Twist())
                    time.sleep(0.05)
        finally:
            record()
            f.close()
            print(f'{engine.state}: giro IMU={math.degrees(engine.angle):.2f} grados. {engine.reason}', flush=True)
            node.destroy_node()
            rclpy.try_shutdown()
    return 1 if engine.state == 'FALLO' else 0


if __name__ == '__main__':
    raise SystemExit(main())
