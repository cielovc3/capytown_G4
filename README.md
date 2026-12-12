# CapyTown G4 · GranPrix Delivery Semiautónomo

Robótica · Universidad ESAN · 2026-II · Sección S-003

**Equipo 04** · Cielo, Daniela, Italo y Hugo.

El Yahboom MicroROS-Pi5 recorre el circuito en sentido antihorario y se detiene en cada dock para intercambiar una pieza con un brazo JetCobot. ROS 2 controla el movimiento y los AprilTags guían el acople. El carrito, los brazos, el tablero y Race Control se comunican por MQTT. La meta de la tanda es completar cuatro vueltas en hasta 12 minutos.

[Prueba sin hardware](#prueba-sin-hardware) · [Arranque con el carrito real](#arranque-con-el-carrito-real) · [Resultados de las pruebas](#resultados-de-las-pruebas) · [Archivos de evidencia](#archivos-de-evidencia)

## Flujo del proyecto

```mermaid
flowchart TD
    RC["Race Control da turno y largada"] --> ROS["Carrito ROS 2 · odometría e IMU"]
    ROS --> A["Cámara y AprilTag guían el acople"]
    A --> Q{"¿Acople verificado?"}
    Q -->|Reintento disponible| A
    Q -->|Intentos agotados| S["Carrito detenido"]
    Q -->|Regreso final a E1| FIN["FIN · cierre del circuito"]
    Q -->|Sí, sigue la tanda| P["Carrito quieto · solicitud MQTT"]
    P --> B["Brazo E1–E4 · carga, cambio o descarga"]
    B -->|Primer rechazo o espera agotada| P
    B -->|Cambio confirmado| PIT["Cierre de pit · pose, cd y ca"]
    B -->|Segundo fallo| F["Marca el pit fallido"]
    F --> PIT
    PIT -->|Siguiente dock| ROS
    B -. resultado MQTT .-> J["Race Control valida la vuelta"]
    PIT -. anuncio de vuelta en E4 .-> J
    PIT -. mediciones .-> CSV["CSV de la tanda"]
    FIN -. cierre local .-> CSV
    ROS -. telemetría MQTT .-> WEB["Tablero de pits"]
    WEB -. mandos MQTT .-> ROS
```

El controlador lee `/odom`, `/imu` y `/tag/dock` y manda el avance y el giro por `/cmd_vel`. Busca el tag del dock esperado y verifica el acople con un error de posición de hasta **4 cm** y un error angular de hasta **6°**. Si falla la alineación, puede reintentar hasta dos veces. [Controlador del carrito](scripts/granprix/tramo.py) · [Control de acople](scripts/granprix/acople_tag.py)

El carrito espera quieto la respuesta del brazo. Si la estación rechaza el pedido o transcurren **45 s** sin respuesta, lo reenvía una vez. Si el segundo intento falla, registra el pit fallido y puede continuar hacia el siguiente dock. Al cerrar el pit, actualiza su referencia de pose y las escalas de distancia (`cd`) y giro (`ca`). [Puente MQTT](scripts/granprix/puente_mqtt.py) · [Medición y calibración del pit](scripts/granprix/pit.py)

En **E4** el carrito anuncia la vuelta por MQTT. El regreso a **E1** cierra el circuito en el CSV local. Race Control valida las vueltas con el orden de las estaciones y los resultados de sus intercambios. [Registro de vueltas](scripts/granprix/evidencias.py) · [Criterio de Race Control](https://github.com/codeplai/GranPrix/blob/main/pc-race/src/pc_race/dominio/vuelta.py#L51-L89)

## Sensores, odometría y montaje

| Entrada | Uso en el carrito |
|---|---|
| Encoders | `odom_corrector` transforma `/odom_raw` en `/odom` para seguir la posición y el rumbo. |
| IMU | El giroscopio aporta la velocidad angular por `/imu` para controlar el giro. |
| Cámara y AprilTags | La cámara publica la pose relativa a la cruz por `/tag/dock` para corregir el acople. |
| LiDAR | No se usa en el GranPrix de G4. |
| Lectura de batería | El tablero muestra el voltaje y `sensores.csv` lo registra cuando hay una lectura disponible. |

**Plataforma de carga.** La placa lateral tiene un alojamiento recortado donde se apoya la pieza. **La superficie de apoyo está a 9,3 cm del suelo**, dentro del intervalo de 9 a 12 cm del reto. El modelo de G4 usa un desplazamiento lateral nominal de 11 cm desde el centro del carrito hasta el punto de entrega.

## Estaciones y piezas

| Estación | Operación del brazo | Pieza al salir |
|---|---|---|
| E1 | Carga A desde el almacén | A, roja |
| E2 | Retira A y carga B | B, verde |
| E3 | Retira B y carga C | C, azul |
| E4 | Descarga C | Plataforma vacía |

Cada Jetson debe tener los puntos enseñados de su rol. E1, E2 y E4 usaron el modo normal. En la configuración del 10 de diciembre, **E3 usó cinemática 6-DOF** por el alcance hacia la plataforma, con ajuste radial de **+45 mm** y la corrección automática de `dy` desactivada. `deploy.sh` selecciona el modo a partir de la calibración guardada. [Guía de los cuatro brazos](estacion/GUIA_4_BRAZOS.md) · [Despliegue](estacion/deploy.sh)

## Prueba sin hardware

En Windows, usar **Python 3.12** y clonar `GranPrix` del curso junto a `capytown_G4`. Desde la raíz de `capytown_G4`, crear el entorno e instalar el broker, el cliente MQTT y Race Control. [Instalación de Race Control](https://github.com/codeplai/GranPrix/tree/main/pc-race#instalación)

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install amqtt paho-mqtt
.\.venv\Scripts\python.exe -m pip install -e "..\GranPrix\pc-race"
```

Abrir **cinco terminales PowerShell** desde la misma carpeta y ejecutar un comando por terminal, en este orden.

| Terminal | Comando |
|---|---|
| 1 · Broker | `.\.venv\Scripts\amqtt.exe` |
| 2 · Race Control | `.\.venv\Scripts\pc-race.exe` |
| 3 · Cuatro estaciones simuladas | `.\.venv\Scripts\python.exe estacion/estacion_mqtt.py --todas --broker 127.0.0.1` |
| 4 · Tablero de G4 | `.\.venv\Scripts\python.exe scripts/granprix/tablero_pits.py --broker 127.0.0.1 --equipo 4 --puerto_web 8081` |
| 5 · Carrito simulado | `.\.venv\Scripts\python.exe scripts/granprix/simular_carrera.py --broker 127.0.0.1 --equipo 4 --vueltas 4` |

En [Race Control](http://127.0.0.1:8080), crear la tanda con el **equipo 4** y dar la largada. En el [tablero de G4](http://127.0.0.1:8081) se ven los estados de las estaciones, la telemetría y el avance de las vueltas. El equipo comprobó el conteo de dos vueltas en la prueba local sin hardware. [Simulador de G4](scripts/granprix/simular_carrera.py)

## Arranque con el carrito real

1. **PC del juez.** Iniciar el broker MQTT y Race Control. En los comandos del Pi5 y los Jetson, sustituir `IP_DEL_BROKER` por la IP de la PC donde corre el broker.
2. **Pi5.** Con el agente micro-ROS activo, cargar ROS 2 Humble y el entorno del espacio de trabajo. El entorno del carrito requiere OpenCV con ArUco y `paho-mqtt`. Usar `ROS_DOMAIN_ID=20`, la configuración documentada de G4. Desde la raíz del repositorio, ejecutar cada línea en su propia terminal. [Preparación del paquete ROS 2](docs_paquete.md)

   ```bash
   ros2 launch capytown_esan bringup.launch.py
   python3 scripts/granprix/camara_apriltag.py
   python3 scripts/granprix/tramo.py --ros-args -p dock_inicial:=1 -p tramos:=16 -p equipo:=4 -p broker:=IP_DEL_BROKER -p esperar_iniciar:=true
   python3 scripts/granprix/tablero_pits.py --broker IP_DEL_BROKER --equipo 4 --puerto_web 8080
   ```

   Los **16 tramos** cubren cuatro circuitos con retorno a D1.

3. **Jetson de cada brazo.** Con los puntos enseñados en `estacion/puntos_E<n>.json`, ejecutar el despliegue desde el repositorio y sustituir `NUMERO_DE_ESTACION` por el rol del brazo, del 1 al 4.

   ```bash
   bash estacion/deploy.sh NUMERO_DE_ESTACION IP_DEL_BROKER 50 main
   ```

4. **Largada.** Con el carrito colocado antes de D1 y los cuatro brazos conectados, dar el turno al equipo 4 y habilitar la carrera en Race Control. Pulsar **Iniciar** en el tablero de G4.

### Acceso a los tableros

| Entorno | Race Control | Tablero de G4 |
|---|---|---|
| Prueba en laptop | `http://127.0.0.1:8080` | `http://127.0.0.1:8081` |
| Laboratorio | Puerto 8080 de la PC del juez | `http://10.42.0.1:8080` |
| Red planificada del reto | Puerto 8080 de la PC del juez | `http://192.168.50.104:8080` si el Pi5 tiene la IP prevista |

El tablero de G4 muestra cronómetro, tiempos de sector, estado de E1–E4, escalas, errores de pit y voltaje de batería. El video en vivo se configura con `--video URL`. [Tablero de pits](scripts/granprix/tablero_pits.py)

| Botón | Efecto |
|---|---|
| **Iniciar** | Habilita la marcha con el turno de Race Control. |
| **E-STOP** | Detiene el carrito y mantiene activa la parada. |
| **Reset** | Libera el E-STOP. El carrito espera el botón **Iniciar**. |
| **Reiniciar vuelta** | Descarta el circuito en curso. Colocar el carrito antes de D1 y pulsar **Iniciar**. |

El puente de G4 recibe los mandos en `granprix/eq04/comando`. El tablero declara E-STOP, Reset y Reiniciar vuelta como intervenciones en `granprix/eq04/evento`. [Implementación de los mandos](scripts/granprix/puente_mqtt.py)

## Resultados de las pruebas

**Recorrido.** El carrito permaneció en pista durante **los tres intentos** observados por el equipo. La guía de integración del **10 de diciembre de 2026** documenta una vuelta completa con los ajustes de los cuatro brazos. [Ajustes finales y prueba integrada](estacion/GUIA_4_BRAZOS.md#ajustes-finales-de-cada-brazo-1012-vuelta-completa-ok)

| Estación | Observación del equipo |
|---|---|
| E1 | Dos agarres correctos. |
| E2 | Agarre intermitente, con éxitos y fallas. |
| E3 | Un agarre correcto. |
| E4 | La descarga funcionó una vez. |

**Prueba del 4 de diciembre.** Se probaron por MQTT los roles E1, E2 y E4 con un brazo real. En el ensayo de E1, la estación registró **8,85 s de cambio** y el carrito **8,95 s de pit**. [Resultado MQTT de E1](evidencias/2026-12-04/mensajes_20261128_140026.csv#L160) · [Registro del pit](evidencias/2026-12-04/pits_20261128_140026.csv#L2)

**Corrección de pose.** En ocho paradas comparables del ensayo preliminar 043310, el error medio de posición bajó de **21,789 a 0,066 cm** y el angular de **2,935° a 0,093°**. [CSV del ensayo](evidencias/2026-12-04/pits_20261128_043310.csv)

Del cierre quedó el recuento del equipo sobre el recorrido y los intercambios. Los tiempos, reintentos e intervenciones de esos tres intentos quedaron sin registro de tanda. El conteo de vueltas válidas quedó sin acta de Race Control.

## Predicción previa a la tanda

**Elaboración** · 6 de diciembre de 2026, 20:32:51 (Lima, UTC−05:00)

**Responsable del registro** · Daniela, equipo G4

| Indicador | Predicción |
|---|---|
| Tiempo medio por vuelta | **119 s (1 min 59 s)** |
| Reintentos totales en cuatro vueltas | **3 reintentos estimados** |

Se usó el simulador del reto con cuatro vueltas y la estrategia de pit con reset y recalibración. Su tabla comparativa informa 119 s por vuelta y 21 % de llegadas fuera de tolerancia. Con un reintento por cada llegada de ese tipo, 16 paradas × 0,21 ≈ 3,36 reintentos esperados. El pronóstico se redondea a 3.

[Hoja de predicciones de G4](prediccion_granprix_G4.pdf) · [Simulador del reto](https://claude.ai/artifact/GcNeqope3A6rD2HLU4tqm6#simulador)

La hoja quedó publicada en GitHub el 6 de diciembre de 2026 a las 21:12:26 (Lima, UTC−05:00). [Registro de publicación](https://github.com/cielovc3/capytown_G4/commit/8455c41e62821d1d88d9ce80a5d929c7f7f95252)

## Archivos de evidencia

Los CSV disponibles corresponden a [pruebas preliminares](evidencias/2026-12-04). En una corrida con MQTT, `tramo.py` organiza los archivos de la tabla en `csv/tanda_<fecha>/`. [Registro de la tanda](scripts/granprix/evidencias.py)

| Archivo | Qué contiene |
|---|---|
| `vueltas.csv` | Hora de inicio y fin, tiempo total, cuatro sectores, intervenciones y validez local del circuito. |
| `pits.csv` | Error de pose antes y después del reajuste, escalas `cd` y `ca`, duración y reintentos por parada. |
| `sensores.csv` | Odometría, IMU, velocidades ordenadas y voltaje disponible. |
| `tramo.csv` | Estado del controlador, dock, pose, detecciones del tag y velocidades ordenadas durante el recorrido. |
| `intervenciones.csv` | Hora, tipo, origen y descripción de cada intervención registrada. |
| `mensajes.csv` | Tópico, dirección y contenido de los mensajes MQTT enviados y recibidos por el carrito. |

La evidencia de una tanda se complementa con el resultado de Race Control, el video por vuelta y el rosbag. Para la grabación, el carrito publica `/pit/medicion` y `/pit/calibracion`. **El rosbag de los tres intentos del cierre quedó sin registro disponible.**

[Repositorio de G4](https://github.com/cielovc3/capytown_G4) · [Race Control y contrato MQTT del curso](https://github.com/codeplai/GranPrix) · [Consigna del reto](https://claude.ai/artifact/GcNeqope3A6rD2HLU4tqm6#reto)

## Documentación de RC-0 y RC-1

<details>
<summary>Ver las calibraciones y pruebas anteriores</summary>

# capytown_G4 — RC-0 Primer arranque y calibración

Robótica (08079) · ESAN · 2026-2

| Campo | Valor |
|---|---|
| Sección | S-003 |
| Variantes (calibración / validación) | A1 / A2 |
| Robot | MicroROS-Pi5 (roscar6) |
| ROS_DOMAIN_ID | 20 (fijo, por indicación del docente) |
| r final [m] | 0.03114 |
| b_eff final [m] | 0.2296 |
| W medido con regla [m] | 0.14 |

## Integrantes y roles
| Integrante | Rol |
|---|---|
| Daniela | Integración |
| Italo | Control |
| Hugo | Planificación |
| Cielo | Percepción |

## Resultados
| Prueba | Resultado |
|---|---|
| Recta (calibración A1) | error final ≤ 2 % con r = 0.03114 (`linea_recta.csv`) |
| Giro (calibración A1) | convergió: 357°, error 0.83 % con b_eff = 0.2296 (`calibration_log.csv`) |
| Validación A2, rectas | error 3.41 % y 3.09 %, desvío lateral ≤ 0.1 cm (`validacion.csv`) |
| Validación A2, giro | 363°, error 0.83 % (`validacion.csv`) |

## Cómo reproducir
1. En la Pi: `sh ~/ros2_humble.sh` (entra al contenedor `ros2_dev`).
2. `cd /root/yahboomcar_ws && colcon build --packages-select capytown_esan --symlink-install && source install/setup.bash`
3. `ros2 launch capytown_esan bringup.launch.py`
4. Recta: `bash scripts/prueba_recta.sh <nombre_bag>` · Giro: `ros2 run capytown_esan calibrate_beff --ros-args -p b_eff:=0.2296`
5. Gráficas: desde la carpeta del repo, `ros2 run capytown_esan plot_odom` (genera `plots/<bag>.png`).

## Entregables
- `config/wheel_params.yaml` — r y b_eff calibrados
- `setup_log.txt`, `setup_rqt_graph.png` — arranque (Parte A)
- `linea_recta.csv`, `calibration_log.csv`, `validacion.csv`
- `bags/rc0_recta`, `bags/rc0_giro`, `bags/rc0_val_recta`, `bags/rc0_val_recta_2`, `bags/rc0_val_giro`
- `capytown_esan/plot_odom.py` y `plots/`
- `predicciones.md`, `informe.pdf`

## Historial y archivos de apoyo
- `calibration_log_hw_anterior.csv`, `calibration_log_bruto.csv`, `calibration_pruebas.csv`: calibración del giro con el motor dañado (antes del cambio de motor y llanta).
- `calibration_log_bruto_hw_nuevo.csv`: todas las corridas con el motor nuevo, incluidas las de batería baja y cartulina suelta.
- `calibration_log_sin_cinta.csv`: calibración con el motor nuevo antes de fijar las llantas con masking tape.
- `bags/rc0_recta_c1` … `c11`: corridas de la recta (c8–c11 verifican r tras los cambios de hardware). `bags/rc0_giro_i*`: iteraciones del giro con el hardware anterior.
- `recta_lazo_cerrado.csv`, `bags/rc0_recta_cl1`, `scripts/recta_cerrada.py`: mejora propuesta (recta con corrección de rumbo), fuera del método oficial.
- `scripts/`: utilidades de prueba y diagnóstico (`prueba_recta.sh`, `revisar_bag.py`, `medir_giro.py`).

## Notas
- Los bags se grabaron con `capytown_esan/record_bag.py` (rosbag2_py) porque el robot no tiene internet para instalar `ros2 bag`.
- Se reemplazaron el motor y una llanta por una falla mecánica, y luego la batería. Tras cada cambio se rehízo b_eff y se verificó r.
- Las llantas patinaban sobre el aro; se fijaron con una capa de masking tape en las 4 ruedas. La calibración final de b_eff se hizo con las llantas fijas.
- El giroscopio del robot publica velocidad angular en cero, por lo que no se pudo usar para verificar los giros.


---

# capytown_G4 — RC-1 Control en lazo cerrado (Simulador y Robot Real)

## Parametros de ruido en simulacion
* **Niveles de ruido evaluados:** `low` (default) y `medium` (estres).
* **Nivel usado para sintonizacion principal:** `low`.

## Parametros finales (`config/rc1_pid.yaml`)
| Parametro | Valor Simulador | Valor Robot Real (`roscar6`) |
|---|---|---|
| `wheel_radius` [m] | 0.03114 | 0.0322 |
| `wheel_separation` [m] | 0.2296 | 0.2307 |
| `kp` / `ki` / `kd` (Recta 1D) | 3.0 / 0.50 / 4.0 | 3.0 / 0.05 / 2.5 |
| `kp` / `ki` / `kd` (Cuadrado 3B) | 3.0 / 0.00 / 4.0 | 1.8 / 0.00 / 1.5 |
| `kp_yaw` / `kd_yaw` | 10.0 / 0.8 | 4.5 / 0.8 |
| `linear_speed` / `max_angular` | 0.20 m/s / 1.00 rad/s | 0.10 m/s / 0.75 rad/s |

## Resultados Parte E (Robot Real `roscar6`)
| Experimento | Criterio Rubrica | Resultado Odom | Resultado Fisico Real |
|---|---|---|---|
| **E5 — Giro 90° (`run2`)** | Error final <= 3° | Error: 1.19° (t_s = 2.77 s) | **89.0°** (error 1.0°) |
| **E6 — Recta 1D (`run3`)** | Error final <= 5 cm | \|e\| medio 5.15 cm | **0.0 cm** de desvio lateral (avance 200 cm) |
| **E7 — Cuadrado 3A (Lazo abierto)** | Referencia base | Cierre: 60.20 cm (355.5°) | Cierre real: **65.0 cm** |
| **E7 — Cuadrado 3B (`run1-3`)** | Promedio <= 25 cm y < 3A | Promedio Odom: 10.31 cm | `run1`: 30.0 cm, `run2`: 19.0 cm, `run3`: 20.0 cm (**Promedio: 23.0 cm**) |

## Bitacora de re-sintonia (Simulador -> Robot Real)
1. **Recta 1D (Reduccion de `ki` y ajuste de `wheel_radius`):** Con las ganancias del simulador (`kp=3.0, ki=0.5, kd=4.0`), la friccion estatica inicial del piso genero *integral windup* y un desvio fisico de 13.5 cm (`run1`). Se redujo `ki` a `0.05` y `kd` a `2.5` (`run2`: 12.0 cm, avance 204 cm) y se ajusto `wheel_radius` de `0.0328` a `0.0322`, logrando **0.0 cm** de error lateral final en 200 cm (`run3`).
2. **Cuadrado 3B (Suavizado de `kp_yaw`, `kp` y `max_angular`):** En el chasis *skid-steer* de 4 ruedas fijas, las ganancias altas del simulador (`kp_yaw=10.0, kp=3.0`) provocaban patinaje lateral al corregir rumbo y girar en las esquinas. Se redujeron a `kp_yaw=4.5, kd_yaw=0.8` y `kp=1.8, kd=1.5` con `linear_speed=0.10 m/s` y `max_angular=0.75 rad/s`.
3. **Compensacion de patinaje en giro (`wheel_separation`):** A velocidad angular moderada (`0.75 rad/s`), se ajusto `wheel_separation` en `/odom_corrector` a `0.2307 m`, reduciendo el error de cierre fisico de 65.0 cm (lazo abierto 3A) a **30.0 cm (`run1`), 19.0 cm (`run2`) y 20.0 cm (`run3`)**, alcanzando un promedio de **23.0 cm** (<= 25 cm).

## Tabla de transferencia (Criterio E8)
**Prueba:** Recta 1D con las mismas ganancias del simulador (`kp=3.0, ki=0.5, kd=4.0`).
| Metrica | Simulador (`exp1d_sim`) | Robot Real (`recta_1d_real_run1`) | Analisis |
|---|---|---|---|
| Cierre real (desvio) | **0.54 cm** | **13.5 cm** | La friccion estatica del robot real genero *integral windup*, causando sobrecorreccion. |
| Accion tomada | n/a | Reduccion de `ki` a 0.05 y `kd` a 2.5 | Al eliminar el windup (`run3`), el desvio fisico bajo a 0.0 cm. |

## Como reproducir RC-1
1. Levantar driver y corrector de odometria:
   `ros2 launch capytown_esan bringup.launch.py`
2. Cargar parametros calibrados en `/odom_corrector`:
   `ros2 param set /odom_corrector wheel_radius 0.0322 && ros2 param set /odom_corrector wheel_separation 0.2307`
3. Ejecutar controlador PID (`scripts/rc1/cuadrado_controller.py`):
   `python3 scripts/rc1/cuadrado_controller.py --ros-args --params-file config/rc1_pid.yaml -p experimento:=cuadrado`
4. Generar graficas PNG de 3B:
   `python3 scripts/rc1/09_plot_csv.py csv/cuadrado_3b_real_run3.csv --experimento cuadrado --lado 2.0`

## Entregables RC-1 (Partes A a F)
- `csv/hoja_resultados.csv` — Tabla maestra con pruebas de simulacion y robot real.
- `config/rc1_pid.yaml` — Parametros odometricos y ganancias PID (simulador y robot).
- `csv/` y `plots/` — Series `.csv` y graficas `.png` para todos los experimentos.
- `bags/` — Grabaciones `ros2 bag` de las corridas reales (`rc1_real_*`).
- `predicciones_c.md` y `docs_paquete.md` — Predicciones teóricas y documentación.
- `informe.pdf` — Informe consolidado de resultados (1 pagina).

## Notas
* Se conserva la evidencia de la primera re-sintonia de giro (`giro90_real_kd04_run1.csv` y bag asociado) justificando el paso a `kd_yaw=0.8`.

</details>
