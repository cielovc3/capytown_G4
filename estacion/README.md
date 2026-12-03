# Estación (JetCobot) · G4

Programa de la estación del GranPrix: **un solo programa, el rol por número de estación**.

| Estación | Rol | Llega en la cuna | Sale en la cuna |
|---|---|---|---|
| E1 | carga A | nada | A |
| E2 | cambia A por B | A | B |
| E3 | cambia B por C | B | C |
| E4 | descarga C | C | nada |

Basado en el parcial del G4 (`Gran_Reto_JetCobot_PARCIAL`): conexión por `/dev/ttyUSB0`,
pinza 100/10, enseñar puntos moviendo el brazo con la mano y esperar llegada con reenvío.

## Archivos

| Archivo | Qué hace |
|---|---|
| `brazo.py` | Conexión y movimientos del JetCobot (`Brazo`) y un `BrazoSimulado` para probar sin brazo |
| `geometria.py` | Corrige el punto de la cuna con la pose del carrito (`dx`, `dy`, `dth`) |
| `estrategia.py` | `EstrategiaDeCambio.cambiar(pose, pieza_trae)` → `ResultadoCambio(ok, pieza_dejo, t_cambio, error)` |
| `ensenar_puntos.py` | Enseña HOME, almacén, depósito y calibra la cuna (dos poses del carrito) |
| `probar_cambio.py` | Ejecuta un cambio a mano, sin MQTT (o simulado) |
| `puntos_E<n>.json` | Puntos enseñados de cada estación (lo genera `ensenar_puntos.py`) |

## Uso

```bash
~/apagar_todo.sh && sudo systemctl stop yahboom_app.service   # libera /dev/ttyUSB0
cd ~/capytown_G4/estacion
python3 ensenar_puntos.py --estacion 1                  # enseñar (sostener el brazo)
python3 probar_cambio.py --estacion 1 --simulado        # ver la secuencia sin mover
python3 probar_cambio.py --estacion 1 --velocidad 20    # cambio real, despacio
```

Cuna del carrito: ménsula lateral derecha, centro a 11 cm del centro del carrito
(`geometria.CUNA_EN_CARRO`). Pendiente: nodo MQTT (`solicitud` → `resultado`) y `deploy.sh`.
