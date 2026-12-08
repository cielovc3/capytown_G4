# `estrategia_6dof_experimental.py` — Guía rápida para el equipo G4 y Claude

> **⚠️ AVISO IMPORTANTE:** Este módulo es una **versión experimental creada en simulador el 08/12/2026** y **AÚN NO HA SIDO PROBADA EN EL BRAZO JETCOBOT FÍSICO REAL**.
>
> No modifica `estrategia.py`, `estacion_mqtt.py`, `diagnostico.py` ni `deploy.sh`. Mientras no se ejecute este archivo explícitamente, los 4 brazos siguen corriendo el código estable habitual.

---

## 1. Contexto para Claude (resumen del cierre del 07/12)

Estado confirmado de los 4 brazos el 07/12 (guardado en cada Jetson en `puntos_E<n>.json`):

| Brazo | Estado el 07/12 | Ajustes confirmados (`diagnostico.py`) |
|---|---|---|
| **E1** | Funcionaba bien | `--ajuste -6` (radial `0`, altura `0`) |
| **E2** | Funcionaba perfecto | `--ajuste 0 --radial 0 --altura 0` (almacén re-enseñado) |
| **E4** | Funcionaba bien (~5.2 s) | `--ajuste 0 --radial 9 --altura 0` |
| **E3** | **Único brazo con problema** | No avanzaba más hacia el carro (`cuna=[112.85, -64.68, 62.84, -87.89, 9.22, -42.27]`, `arriba=[110.56, -56.51, 44.20, -76.72, 10.45, -42.53]`) |

### Por qué se trabó E3 el 07/12 (verificado con modelo 6-DOF exacto)

Se ajustaron los parámetros DH estándar del myCobot 280 / JetCobot (`d1=131.13, a2=-110.41, a3=-96.17, d4=64.59, d5=72.95, d6=48.64`) contra los 8 pares reales `(angulos, coords)` de `evidencias/2026-12-04/puntos_E2.json` obteniendo **error medio de 0.18 mm** (máximo `0.31 mm`). Al evaluar los ángulos reales de E3 sobre `estrategia.py` (`a7200b5`) aparecieron 4 causas concretas:

1. **`cuna_arriba` falla en silencio desde `--radial 20`:** en `estrategia.py:241`, `mover_radial(arr_a, ..., avisar=False)` excede el círculo 2D (`203.4 mm`) en `dr=+20 mm` y vuelve a `0 mm` sin aviso. Como `_dejar_cuna` interpola `0.4*arriba + 0.6*cuna` (`SOLTAR_FRAC=0.6`), pasar de `19` a `20` hace **retroceder** el soltado `8.7 mm`.
2. **`cuna` resetea a 0 mm desde `--radial 38`:** en `estrategia.py:65-68`, cuando Newton no converge en 12 iteraciones devuelve `list(ang)` sin mover nada (por eso `--radial 50` regresó el brazo a `0 mm`).
3. **`--altura +10` achica el alcance horizontal:** el brazo en E3 está por encima del hombro (`z > 0`), así que subir `Z` empuja el punto **fuera** del círculo `203.4 mm` y rompe `cuna_arriba` desde `dr=+10`. Además hubo confusión de ejes: el usuario decía *"muy bajo verticalmente"* en vista superior (= cerca del brazo, eje radial), no altura `Z`.
4. **Deriva lateral por `d4 = 64.59 mm` y `dy` sin corregir:** el modelo plano 2D ignora el offset lateral de muñeca (`d4`), así que cada `+22 mm` de `--radial` desplaza la pinza ~`9 mm` hacia la cola del carro (`-X`). Además `_cuna_angulos()` imprime el error radial de `dy` como `sin corregir`.

---

## 2. Qué hace `estrategia_6dof_experimental.py`

Es una subclase de `EstrategiaDeCambio` (`Estrategia6DOFExperimental`) escrita solo con Python estándar (`math`, sin `numpy` ni `scipy`):

- **`fk_6dof(q_deg)`:** cinemática directa 6-DOF calibrada a `0.18 mm`.
- **`mover_6dof(ang, dx_mm, dy_mm, dz_mm, pitch_extra_deg=0.0)`:** solver inverso por mínimos cuadrados amortiguados (*Damped Least Squares*) sobre `(J1, J2, J3)` manteniendo `J2+J3+J4` constante (+ `pitch_extra_deg` opcional hasta `10°`):
  - Compensa `d4` automáticamente con `J1` (avance radial recto sin deriva lateral).
  - Pondera `Z` por `4.0×` (`peso_z=4.0`) para que la pinza nunca baje contra el fondo de la cuna al acercarse al límite de alcance.
  - Nunca resetea a `0 mm`: se detiene en el alcance máximo seguro dentro de límites de servo (`|J1|≤165°`, `|J2..J4|≤155°`).
- **`auto-dy` opcional (tope `±30 mm`):** usa `pose=(dx, dy, dth)` del carrito para compensar también el error lateral `dy` respecto a `pose1`. Se puede apagar al instante con `--sin_autody` (o `G4_AUTO_DY=0`).
- **Corrección menor en `_dejar_cuna`:** reenvía `a_home=a_home` a `_salir_de_cuna()` (en `estrategia.py:294` faltaba y devolvía a HOME antes de liberar al carrito).

---

## 3. Protocolo seguro de prueba al volver al laboratorio

### Opción rápida (SIN usar este archivo — 30 s en E3)
Si quieren probar primero con el `estrategia.py` actual sin cambiar código, el rango máximo donde **ambos** (`cuna` y `cuna_arriba`) convergen sin tocar el fondo de la cuna es:

```bash
cd ~/capytown_G4/estacion
python3 diagnostico.py 3 --ajuste -0.5 --radial 22 --altura -4
# Si aún faltan ~3 mm hacia adelante:
# python3 diagnostico.py 3 --ajuste -1.0 --radial 24 --altura -6
bash deploy.sh 3 172.51.1.8 50
```
*(Con el código actual: no pasar de `--radial 24` con `--altura -6`, ni bajar `--altura` a `-10` porque la pinza rozaría el fondo de la cuna.)*

---

### Opción 6-DOF experimental (probar solo en E3 sin tocar nada más)

#### Paso 1 — Prueba en seco (NO conecta ni mueve el brazo)
En la Jetson de E3:
```bash
cd ~/capytown_G4 && git pull && cd estacion
python3 estrategia_6dof_experimental.py --seco --estacion 3 --ajuste 2 --radial 25 --altura 0
```
Revisa que los ángulos `TOMAR` y `SOLTAR` sean razonables (`J2`, `J3`, `J4` lejos de `±155°`) y que `dZ` sea cercano a `0 mm`.

#### Paso 2 — Primera prueba física por MQTT (lenta y SIN `auto-dy`)
Detener la estación normal, fijar los ajustes iniciales de E3 (`--altura 0`!) y arrancar a velocidad baja (`30`) para observar con tranquilidad y mano lista en el interruptor/Ctrl+C:
```bash
bash deploy.sh parar; ~/apagar_todo.sh
python3 diagnostico.py 3 --ajuste 2 --radial 25 --altura 0
python3 estrategia_6dof_experimental.py --mqtt --estacion 3 --rol 3 --broker 172.51.1.8 --velocidad 30 --sin_autody
```
Probar solo D3 con el carro (`tramo.py ... dock_inicial:=3 tramos:=1`). Afinar `--radial` (ahora sí responde hasta `+45 mm` sin resetear ni desviarse de lado) y `--ajuste` si hace falta.

#### Paso 3 — Activar `auto-dy` y subir velocidad a 50
Cuando el agarre y soltado en D3 salgan limpios sin `auto-dy`, quitar `--sin_autody` y subir a velocidad `50`:
```bash
python3 estrategia_6dof_experimental.py --mqtt --estacion 3 --rol 3 --broker 172.51.1.8 --velocidad 50
```
*(Si un acople muy lejano necesita alcance extra, se puede añadir `--pitch 6` para inclinar 6° la muñeca `J4`.)*

---

## 4. Cómo desactivar y volver atrás en 5 segundos

En cualquier momento, si algo no se comporta como se esperaba:

1. Presionar **`Ctrl+C`** en la terminal de la Jetson.
2. Relanzar la estación estable de siempre (que jamás fue modificada):
   ```bash
   bash ~/capytown_G4/estacion/deploy.sh 3 172.51.1.8 50
   ```
   *(También se puede pasar `--modo_original` al script experimental para forzar el algoritmo 2D original.)*

---

## 5. Nota para Claude si las pruebas físicas salen bien

Si la prueba física en E3 (y opcionalmente en E1/E2/E4) funciona bien en el laboratorio:
- No hace falta duplicar código en producción: se puede importar `mover_6dof` desde `estrategia.py` o cambiar la importación en `estacion_mqtt.py` detrás de un flag `--experimental_6dof`.
- Antes de habilitar `auto-dy` en E1/E2/E4 durante la tanda oficial, verificar en 1 vuelta completa que la lectura `dy` del AprilTag en los 4 docks no tenga sesgos de pared (el tope `MAX_AUTO_DY_MM = 30.0` protege contra lecturas anómalas).
