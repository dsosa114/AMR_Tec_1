#!/usr/bin/env python3
"""
Prueba SOLO DE LECTURA contra el Feather real (no le manda nada, no mueve nada).

Verifica:
  1.1  que el puerto se abre en modo exclusivo (un segundo intento debe fallar)
  -    que la telemetría JSON llega y que link_monitor.parse_line la entiende
  -    cada cuánto llega (para los umbrales de latido y eco)
  -    qué firmware corre: si trae "wd", es v3.2+ (con watchdog serial)

Uso (con el Master y cualquier otro programa del Feather apagados):
    python3 examples/prueba_lectura_feather.py
    python3 examples/prueba_lectura_feather.py --puerto /dev/interprete --segundos 5
"""
import argparse
import statistics
import sys
import time

from pathlib import Path

import serial

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # raíz del repo (rebe/)
from rebe.control.link_monitor import parse_line  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--puerto", default="/dev/interprete")
ap.add_argument("--segundos", type=float, default=5.0)
a = ap.parse_args()

ser = serial.Serial(a.puerto, 115200, timeout=0.1, exclusive=True)

# 1.1: un segundo proceso (aquí, un segundo open) no debe poder abrirlo
try:
    serial.Serial(a.puerto, 115200, timeout=0.1, exclusive=True).close()
    print("1.1  FALLA: se pudo abrir el puerto dos veces")
    ok_excl = False
except serial.SerialException:
    print("1.1  OK: el segundo intento de abrir el puerto fue rechazado")
    ok_excl = True

buf, tels, otras, malas = "", [], [], 0
t_end = time.monotonic() + a.segundos
while time.monotonic() < t_end:
    buf += ser.read(4096).decode("utf-8", "ignore")
    *lineas, buf = buf.split("\n")
    for ln in lineas:
        ln = ln.strip()
        if not ln:
            continue
        d = parse_line(ln)
        if d is not None:
            tels.append((time.monotonic(), d))
        elif ln.startswith("{"):
            malas += 1
        else:
            otras.append(ln)
ser.close()

print(f"telemetría: {len(tels)} líneas en {a.segundos:g} s, {malas} JSON inválidos, {len(otras)} líneas de texto")
if len(tels) < 2:
    print("FALLA: casi no llegó telemetría (¿Feather conectado? ¿TEL OFF?)")
    sys.exit(1)
dt = [b[1]["t"] - a_[1]["t"] for a_, b in zip(tels, tels[1:])]
print(f"periodo (reloj del Feather): media {statistics.mean(dt):.0f} ms, max {max(dt)} ms")
last = tels[-1][1]
fb = last.get("fb", {})
print(f"modo={last.get('modo')}  radio vivo={last.get('radio', {}).get('vivo')} fs={last.get('radio', {}).get('fs')}")
print(f"tx={last.get('tx')}")
print(f"fb.dir={fb.get('dir')}  fb.brk={fb.get('brk')}")
if "wd" in last:
    print(f"firmware v{last.get('fw', '3.2')}: wd={last['wd']} sinRadio={last.get('sinRadio')}")
else:
    print("firmware SIN watchdog serial (v3.1 o anterior)")
for ln in otras[:5]:
    print("texto:", ln)
sys.exit(0 if ok_excl else 1)