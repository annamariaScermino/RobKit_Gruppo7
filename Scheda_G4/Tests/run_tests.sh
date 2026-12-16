#!/bin/sh
# Test software del CAN e del Sabertooth, sul PC. Dalla cartella del repo:
#   sh Scheda_G4/Tests/run_tests.sh
# Controlla che can_comm.h/.c siano uguali su tutte le schede, poi compila
# e lancia i test. Esce con 0 solo se va tutto bene.
set -e
cd "$(dirname "$0")/../.."
CC=${CC:-gcc}
OUT=${TMPDIR:-/tmp}
FLAGS="-std=c99 -Wall -Wextra -Werror"

echo "== copie di can_comm uguali =="
for f in Scheda_H7/Inc/can_comm.h Scheda_G40/Core/Inc/can_comm.h Scheda_ESP32/lib/comm/can_comm.h; do
  cmp Scheda_G4/Core/Inc/can_comm.h "$f"
done
for f in Scheda_H7/Src/can_comm.c Scheda_G40/Core/Src/can_comm.c Scheda_ESP32/lib/comm/can_comm.c; do
  cmp Scheda_G4/Core/Src/can_comm.c "$f"
done
echo "ok"

echo "== test_can_comm (formato frame, seq, CRC-8) =="
$CC $FLAGS -IScheda_G4/Core/Inc Scheda_G4/Tests/test_can_comm.c \
    Scheda_G4/Core/Src/can_comm.c -o "$OUT/test_can_comm"
"$OUT/test_can_comm"

echo "== test_can_g40 (nodo motori con HAL finta) =="
$CC $FLAGS -IScheda_G4/Tests/stub_g40 -IScheda_G40/Core/Inc Scheda_G4/Tests/test_can_g40.c \
    Scheda_G40/Core/Src/can_g40.c Scheda_G40/Core/Src/can_comm.c -o "$OUT/test_can_g40"
"$OUT/test_can_g40"

echo "== test_sabertooth (Packetized Serial con UART finta) =="
$CC $FLAGS -IScheda_G4/Tests/stub_sabertooth -IScheda_G40/Core/Inc Scheda_G4/Tests/test_sabertooth.c \
    Scheda_G40/Core/Src/sabertooth.c -o "$OUT/test_sabertooth"
"$OUT/test_sabertooth"

echo "== test_h7_sensors (IMU LSM6DSV16BX + mag LIS2MDL + task test H7 con stub) =="
$CC $FLAGS -IScheda_G4/Tests/stub_h7_sensors -IScheda_H7/Inc \
    Scheda_G4/Tests/test_h7_sensors.c \
    Scheda_H7/Src/robokit_imu.c \
    Scheda_H7/Src/robokit_accel.c \
    Scheda_H7/Src/robokit_gyro.c \
    Scheda_H7/Src/robokit_mag.c \
    Scheda_H7/Src/robokit_sensors_test.c \
    -lm -o "$OUT/test_h7_sensors"
"$OUT/test_h7_sensors"

echo "TUTTI I TEST PASSATI"
