#!/bin/bash
# Libera el brazo: detiene los servicios del sistema y los procesos que tienen el puerto
# (pregunta antes de detener cada uno). Uso: bash estacion/apagar_todo.sh
sudo systemctl stop jetcobot-agent.service yahboom_app.service 2>/dev/null
for p in /dev/ttyUSB*; do
  for pid in $(sudo fuser "$p" 2>/dev/null); do
    echo "$p lo usa el PID $pid: $(ps -o cmd= -p $pid)"
    read -p "  ¿Lo detengo? [s/N] " r
    [ "$r" = "s" ] && kill "$pid" && echo "  detenido"
  done
done
sleep 1
sudo fuser -v /dev/ttyUSB* 2>&1 | grep -q . && echo "Aún ocupado" || echo "Brazo libre ✅"
