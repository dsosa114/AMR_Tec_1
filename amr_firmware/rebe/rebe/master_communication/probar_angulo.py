#!/usr/bin/env python3
"""
PRUEBA DE DIRECCIÓN EN ÁNGULO — maestra (intérprete v3.2)

Manda ángulos a la maestra y muestra el ángulo que la dirección alcanza.

  python probar_angulo.py --port COM3

Al arrancar pone la maestra en MODE SERIAL con el relé apagado (310 0):
freno al 100 %, motor en 0, la dirección sí se mueve.
Escribe:
  10        gira a 10 grados (+ = izquierda, - = derecha)
  r 0.15    gira a 0.15 rad
  > cmd     manda un comando tal cual a la maestra (ej. > STATUS)
  q         salir (regresa la maestra a MODE RADIO)

Requisitos: pip install pyserial
"""
import argparse
import json
import sys
import threading
import time

BAUD = 115200


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="puerto de la maestra (COM3, /dev/ttyACM0...)")
    ap.add_argument("--seg", type=float, default=2.5, help="segundos de seguimiento tras cada comando")
    args = ap.parse_args()

    import serial
    try:
        ser = serial.Serial(args.port, BAUD, timeout=0.2)
    except Exception as e:
        sys.exit(f"No se pudo abrir {args.port}: {e}")
    try:
        ser.dtr = True
    except OSError:
        pass

    estado = {"steer": None, "vivo": True}
    textos = []
    lock = threading.Lock()

    def leer():
        while estado["vivo"]:
            try:
                l = ser.readline().decode(errors="ignore").strip()
            except Exception as e:
                print(f"\n[ERROR] puerto: {e}")
                estado["vivo"] = False
                return
            if not l or l.startswith("#"):
                continue
            if l.startswith("{"):
                try:
                    s = json.loads(l)
                except ValueError:
                    continue
                with lock:
                    estado["steer"] = s.get("steer")
                    estado["modo"] = s.get("modo")
            else:
                with lock:
                    textos.append(l)

    threading.Thread(target=leer, daemon=True).start()

    def cmd(c, espera=0.4):
        with lock:
            textos.clear()
        ser.write((c + "\n").encode())
        time.sleep(espera)
        with lock:
            r = list(textos)
            textos.clear()
        return r

    time.sleep(0.5)
    for c in ("TEL 50", "MODE SERIAL", "310 0"):
        r = cmd(c)
        print(f"{c:12} <- {' | '.join(r) if r else '(sin respuesta)'}")
    time.sleep(0.5)
    with lock:
        st = estado["steer"]
    if st is None:
        print("AVISO: el JSON no trae el bloque 'steer'. ¿La maestra tiene la v3.2?")

    def seguir(seg):
        t0 = time.time()
        while time.time() - t0 < seg:
            with lock:
                st = estado["steer"]
            if st:
                sys.stdout.write(
                    f"\r  pedido {st['cmd_deg']:+7.2f}° ({st['cmd_pct']:3d} %)   "
                    f"alcanzado {st['fb_deg']:+7.2f}° ({st['fb_pct']:3d} %)   "
                    f"error {st['err_deg']:+6.2f}°   edad {st['edad']} ms   ")
                sys.stdout.flush()
            time.sleep(0.1)
        print()

    print("\nEscribe un ángulo en grados (10, -5.5), 'r 0.15' en radianes, '> cmd' o 'q'.\n")
    try:
        while estado["vivo"]:
            t = input("ángulo > ").strip()
            if not t:
                seguir(args.seg)
                continue
            if t.lower() == "q":
                break
            if t.startswith(">"):
                r = cmd(t[1:].strip())
                print("  <- " + (" | ".join(r) if r else "(sin respuesta)"))
                continue
            try:
                if t.lower().startswith("r "):
                    c = f"RAD {float(t[2:].replace(',', '.')):.4f}"
                else:
                    c = f"ANG {float(t.replace(',', '.')):.2f}"
            except ValueError:
                print("  No entendí. Ejemplos: 10   -5.5   r 0.15")
                continue
            r = cmd(c, espera=0.2)
            print("  <- " + (" | ".join(r) if r else "(sin respuesta)"))
            seguir(args.seg)
    except (KeyboardInterrupt, EOFError):
        print()
    if estado["vivo"]:
        r = cmd("MODE RADIO")
        print("MODE RADIO <- " + (" | ".join(r) if r else "(sin respuesta)"))
    estado["vivo"] = False
    time.sleep(0.3)
    ser.close()


if __name__ == "__main__":
    main()
