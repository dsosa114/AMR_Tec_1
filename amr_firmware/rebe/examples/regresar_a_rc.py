#!/usr/bin/env python3
"""
Devuelve el Feather (firmware v3.3) al control del radio después de un script.

Los scripts de la Jetson mandan "MODE SERIAL", y eso hace que el Feather IGNORE
el switch CH4 hasta recibir "MODE RADIO". Además, al terminar el script deja de
haber comandos y el watchdog queda disparado ("WATCHDOG" en la OLED).

Este script manda, en orden:
    MODE SERIAL desarma el watchdog (si no, "WD 0" lo limpia y a los 250 ms se
                vuelve a disparar porque sigue armado: error de la v3.3)
    210 0       quita la emergencia motriz pedida por la PC
    WD 0        limpia el watchdog disparado
    MODE RADIO  el modo lo vuelve a decidir el switch CH4 del control
y luego muestra 3 s de estado para confirmar.

Uso: python3 examples/regresar_a_rc.py [puerto]
Antes: acelerador del control en CERO y ruedas en el aire.
"""
import sys
import time
from pathlib import Path

import serial

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebe.control.link_monitor import parse_line  # noqa: E402

puerto = sys.argv[1] if len(sys.argv) > 1 else "/dev/interprete"
ser = serial.Serial(puerto, 115200, timeout=0.1, exclusive=True)
time.sleep(0.3)
ser.reset_input_buffer()
for cmd in ("MODE SERIAL", "210 0", "WD 0", "MODE RADIO", "TEL 100"):
    ser.write((cmd + "\n").encode())
    time.sleep(0.1)

buf, t_end, ultimo = "", time.monotonic() + 3.0, 0.0
while time.monotonic() < t_end:
    buf += ser.read(4096).decode("utf-8", "ignore")
    *lineas, buf = buf.split("\n")
    for ln in lineas:
        d = parse_line(ln)
        if d is None:
            if ln.strip():
                print("Feather:", ln.strip())      # respuestas "OK WD limpiado", "OK MODE RADIO..."
            continue
        if time.monotonic() - ultimo >= 0.5:
            ultimo = time.monotonic()
            wd, r = d.get("wd", {}), d.get("radio", {})
            ch = r.get("ch") or []
            print(f"modo={d.get('modo')} usb={d.get('usb')} wd.disp={wd.get('disp')} wd.arm={wd.get('arm')} "
                  f"emg={d.get('tx', {}).get('emg')} | radio vivo={r.get('vivo')} fs={r.get('fs')} "
                  f"edad={r.get('edad')} CH4={ch[3] if len(ch) > 3 else '?'} rc.vel={d.get('rc', {}).get('vel')}")
ser.close()
print("\nListo si ves usb=0 y wd.disp=0. Mueve CH4 a RC: la OLED debe decir RC.")
print("Si 'radio vivo=0' o 'fs=1': el Feather NO está recibiendo el control (receptor/control apagado")
print("o desvinculado) y por eso CH4 no cambia el modo, aunque el watchdog ya esté limpio.")