#!/usr/bin/env bash
# Despliegue de la estación del G4 en una Jetson con JetCobot (reto, sección 5 y 10).
#
#   bash estacion/deploy.sh <rol 1-4> <IP del broker> [velocidad] [tag o rama]
#   bash estacion/deploy.sh 2 192.168.50.10                 # E2, velocidad 50, rama actual
#   bash estacion/deploy.sh 3 192.168.50.10 50 v1.0-final   # E3 con el tag final
#   bash estacion/deploy.sh parar                           # detiene la estación y devuelve el brazo
#
# Qué hace: 1) baja el código (git), 2) libera el puerto del brazo (detiene jetcobot-agent y
# yahboom_app), 3) revisa que existan los puntos enseñados de ese rol y la librería MQTT,
# 4) arranca estacion_mqtt.py en segundo plano con registro en estacion/logs/.
set -u
AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$AQUI/.." && pwd)"
LOGS="$AQUI/logs"
PIDF="$LOGS/estacion.pid"
SERVICIOS="jetcobot-agent.service yahboom_app.service"

parar() {
  if [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null; then
    kill "$(cat "$PIDF")" && echo "Estación detenida (PID $(cat "$PIDF"))."
  else
    echo "No había una estación corriendo."
  fi
  rm -f "$PIDF"
  echo "Devolviendo el brazo a su servicio (pide la contraseña de la Jetson):"
  sudo systemctl start jetcobot-agent.service && echo "jetcobot-agent en marcha."
}

if [ "${1:-}" = "parar" ]; then parar; exit 0; fi

ROL="${1:-}"; BROKER="${2:-}"; VEL="${3:-50}"; REF="${4:-}"
if ! [[ "$ROL" =~ ^[1-4]$ ]] || [ -z "$BROKER" ]; then
  sed -n '2,11p' "$0"; exit 1
fi
mkdir -p "$LOGS"

echo "== 1/4 Código"
cd "$REPO" || exit 1
git fetch --tags origin || echo "   (sin red hacia GitHub: sigo con el código que ya está)"
if [ -n "$REF" ]; then
  git checkout -q "$REF" || { echo "   No existe '$REF'."; exit 1; }
  git pull -q --ff-only origin "$REF" 2>/dev/null || true
else
  git pull -q --ff-only || echo "   (git pull no pudo avanzar: sigo con el código local)"
fi
echo "   $(git log -1 --format='%h %s')"

echo "== 2/4 Puerto del brazo"
if [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null; then
  echo "   Había una estación corriendo: la detengo."
  kill "$(cat "$PIDF")"; sleep 1
fi
for s in $SERVICIOS; do
  if systemctl is-active --quiet "$s"; then
    sudo systemctl stop "$s" && echo "   detenido $s"
  fi
done
PUERTO="$(ls /dev/ttyUSB* 2>/dev/null | head -1)"
if [ -z "$PUERTO" ]; then echo "   No veo /dev/ttyUSB*: ¿el brazo está conectado y encendido?"; exit 1; fi
if command -v fuser >/dev/null && sudo fuser "$PUERTO" >/dev/null 2>&1; then
  echo "   $PUERTO sigue ocupado:"; sudo fuser -v "$PUERTO"; exit 1
fi
echo "   brazo en $PUERTO, libre"

echo "== 3/4 Revisión"
PUNTOS="$AQUI/puntos_E$ROL.json"
if [ ! -f "$PUNTOS" ]; then
  echo "   Falta $PUNTOS: este brazo no tiene puntos enseñados para E$ROL."
  echo "   python3 $AQUI/ensenar_puntos.py --estacion $ROL      (ver GUIA_4_BRAZOS.md)"
  exit 1
fi
python3 -c "import paho.mqtt.client" 2>/dev/null || { echo "   Falta paho-mqtt: pip3 install paho-mqtt"; exit 1; }
python3 -c "import pymycobot" 2>/dev/null || { echo "   Falta pymycobot: pip3 install pymycobot"; exit 1; }
echo "   puntos E$ROL, paho y pymycobot OK"

echo "== 4/4 Arranque: E$ROL, broker $BROKER, velocidad $VEL"
LOG="$LOGS/E${ROL}_$(date +%Y%m%d_%H%M%S).log"
cd "$AQUI" || exit 1
# 10/12: un brazo marcado con calibracion.usar_6dof (diagnostico.py N --modo 6dof) corre la
# estrategia 6-DOF, sin auto-dy. Los demás siguen con estacion_mqtt.py como siempre.
SCRIPT="estacion_mqtt.py"; EXTRA=""
if python3 -c "import json,sys; sys.exit(0 if json.load(open('$PUNTOS')).get('calibracion',{}).get('usar_6dof') else 1)" 2>/dev/null; then
  SCRIPT="estrategia_6dof_experimental.py"; EXTRA="--mqtt --sin_autody"
  echo "   modo 6-DOF (puntos_E$ROL.json lo pide)"
fi
nohup python3 -u $SCRIPT $EXTRA --estacion "$ROL" --broker "$BROKER" --velocidad "$VEL" \
  --puerto_brazo "$PUERTO" > "$LOG" 2>&1 &
echo $! > "$PIDF"
sleep 4
if kill -0 "$(cat "$PIDF")" 2>/dev/null && grep -q "conectada al broker" "$LOG"; then
  echo "   OK: estación E$ROL corriendo (PID $(cat "$PIDF")). Registro: $LOG"
  echo "   Ver en vivo: tail -f $LOG      Detener: bash $AQUI/deploy.sh parar"
else
  echo "   La estación no arrancó bien. Últimas líneas de $LOG:"; tail -15 "$LOG"; exit 1
fi
