# Guía: poner la estación del G4 en los 4 brazos

El programa es **uno solo** (carpeta `estacion/`) y cada brazo lo corre con su rol:
E1 carga A, E2 cambia A por B, E3 cambia B por C, E4 descarga C.
Lo único propio de cada brazo son sus **puntos enseñados** (`puntos_E<n>.json`), porque cada uno
está en otro lugar respecto a su dock.

## Antes del día de carrera (una vez por brazo, ~15 min cada uno)

Con permiso del profesor, en la terminal de cada Jetson:

```bash
git clone https://github.com/cielovc3/capytown_G4.git ~/capytown_G4
cd ~/capytown_G4/estacion
sudo systemctl stop jetcobot-agent.service yahboom_app.service   # libera el puerto del brazo
```

Enseñar los puntos de ese rol (`<n>` = 1, 2, 3 o 4):

| Paso | Comando | Qué se enseña |
|---|---|---|
| 1 | `python3 ensenar_puntos.py --estacion <n> --solo home` | Posición de descanso (automática) |
| 2 | `python3 ensenar_puntos.py --estacion <n> --solo almacen` | E1–E3: las 4 ranuras de la bandeja, **en orden** (1 por vuelta) |
| 3 | `python3 ensenar_puntos.py --estacion <n> --solo deposito` | E2–E4: dónde dejar la pieza que se quita |
| 4 | `python3 ensenar_puntos.py --estacion <n> --solo cuna` | Con el carrito **acoplado solo** en ese dock (pose DESPUES de `tramo.py`, en metros) y un cubo en la cuna: punto de soltar y punto 4–5 cm arriba |

Reglas que aprendimos el 04/12:
- **Fijar la base del brazo** antes de enseñar: si se mueve 1 cm, todos los puntos quedan corridos.
- Pinza **abierta y vertical**, mirando la posición **de frente y de costado**.
- Lejos de la base (más de ~26 cm) el brazo no llega bien: acercar la bandeja o el depósito.
- Probar sin MQTT: `python3 probar_cambio.py --estacion <n> --velocidad 40 --pose DX DY DTH`.
- Si el cubo cae un poco adelante o atrás en la cuna: `AJUSTE_BASE_DEG` en `estrategia.py`
  (cada 1° ≈ 4 mm; el signo depende del brazo, probar ±2).

Al terminar: `sudo systemctl start jetcobot-agent.service`.

## El día de carrera (en los 3 min de cambio de equipo)

En cada Jetson, con su rol y la IP del broker de Race Control:

```bash
bash ~/capytown_G4/estacion/deploy.sh 1 192.168.50.10 50 v1.0-final   # Jetson de E1
bash ~/capytown_G4/estacion/deploy.sh 2 192.168.50.10 50 v1.0-final   # Jetson de E2
bash ~/capytown_G4/estacion/deploy.sh 3 192.168.50.10 50 v1.0-final   # Jetson de E3
bash ~/capytown_G4/estacion/deploy.sh 4 192.168.50.10 50 v1.0-final   # Jetson de E4
```

`deploy.sh` baja el código, libera el puerto del brazo, revisa que estén los puntos del rol y las
librerías, y deja la estación corriendo en segundo plano. Debe terminar con
`OK: estación E<n> corriendo`. Al empezar, E1 toma su primera pieza y E2–E4 esperan estirados
sobre la cuna.

- Ver qué hace: `tail -f ~/capytown_G4/estacion/logs/E<n>_*.log`
- Detener y devolver el brazo: `bash ~/capytown_G4/estacion/deploy.sh parar`

**Antes de la tanda**, el personal recarga la bandeja: la estación reinicia sola su contador de
ranuras cada vez que se lanza con `deploy.sh`.

## Ajustes finales de cada brazo (10/12, vuelta completa OK)

Cada brazo guarda sus ajustes en `puntos_E<n>.json` (solo en su Jetson; copia de respaldo en
`evidencias/2026-12-10/`). Ver o cambiar: `python3 diagnostico.py <n> [--ajuste G] [--radial MM] [--altura MM] [--modo normal|6dof]`.

| Brazo | Jetson | Ajuste (base) | Radial | Altura | Modo |
|---|---|---|---|---|---|
| E1 | 172.32.1.15  | −6°  | 0     | 0 | normal (`estrategia.py`) |
| E2 | 172.32.1.130 | 0°   | 0     | 0 | normal |
| E3 | 172.32.1.131 | 7.5° | 45 mm | 0 | **6-DOF** (`estrategia_6dof_experimental.py`, sin auto-dy) |
| E4 | 172.32.1.23  | 0°   | 9 mm  | 0 | normal |

- `--ajuste` gira la base (de lado a lado, ~4 mm por grado). `--radial` acerca (−) o aleja (+) la
  pinza del brazo. `--altura` sube (+) o baja (−) la pinza.
- E3 tiene la cuna casi al límite del alcance: el modelo plano de `estrategia.py` no llegaba, por eso
  usa la cinemática 6-DOF. Con `--modo 6dof` guardado en su JSON, `deploy.sh 3 ...` lo lanza solo
  (`modo 6-DOF` en la salida). En E3 no pasar de `--radial 45`: más allá el codo queda estirado.
- **Auto-dy queda apagado**: el 10/12 restó 18.5 mm en vez de sumarlos (signo por revisar).
- La IP del broker es la de la PC en la red de ESAN (`ipconfig`, adaptador Ethernet); cambia entre
  días (172.51.1.8 el 07/12, 172.51.1.6 el 10/12).
