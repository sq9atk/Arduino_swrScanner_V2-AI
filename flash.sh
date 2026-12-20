#!/bin/bash
# Wgrywa swrScanner_v2.hex na Arduino Nano. Użycie: bash flash.sh [port]
cd "$(dirname "$0")"
command -v avrdude >/dev/null || { echo "Brak avrdude: sudo apt install avrdude"; exit 1; }
PORT=${1:-$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1)}
[ -z "$PORT" ] && { echo "Nie widzę Arduino (/dev/ttyUSB*, /dev/ttyACM*)"; exit 1; }
[ -w "$PORT" ] || { echo "Brak uprawnień do $PORT: sudo usermod -aG dialout $USER (i przeloguj) albo uruchom z sudo"; exit 1; }
echo "Port: $PORT"
# Nano: stary bootloader 57600, nowy (Optiboot) 115200 – próbujemy oba
for BAUD in 57600 115200; do
  echo "Próba $BAUD bd..."
  if avrdude -p atmega328p -c arduino -P "$PORT" -b $BAUD -D -U flash:w:swrScanner_v2.hex:i; then
    echo "OK – wgrane ($BAUD bd)"; exit 0
  fi
done
echo "Nie udało się. Sprawdź kabel/port albo wgraj .ino z Arduino IDE."; exit 1
