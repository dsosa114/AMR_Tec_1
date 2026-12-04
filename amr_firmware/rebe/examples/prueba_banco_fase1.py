#!/usr/bin/env python3
"""
PRUEBA EN BANCO — FASE 1 (comunicación bilateral Jetson A <-> Feather)
=====================================================================
Carro LEVANTADO (ruedas sin tocar el piso), control RC encendido y enlazado,
una persona con el deadman en la mano, manos lejos de ruedas y volante.

ESTE SCRIPT NUNCA MANDA ACELERADOR: el motor se queda en 0 y el freno puesto en
todas las pruebas, así un paro seguro no frena nada de golpe. Solo se mueve el
volante.

Uso:
    python3 examples/prueba_banco_fase1.py --solo-verificar     # checklist, no manda NADA
    python3 examples/prueba_banco_fase1.py                      # checklist + pruebas
    python3 examples/prueba_banco_fase1.py --calibrar-volante   # mapa % <-> δ [rad]

CALIBRACIÓN DEL VOLANTE (--calibrar-volante): el volante va a varios
porcentajes; en cada uno mides el ángulo REAL de la(s) rueda(s) delanteras
respecto al eje del carro (grados, IZQUIERDA POSITIVA) y lo escribes. Si mides
las dos ruedas escribe "izq,der" (p. ej. "12.5,10.8") y se promedian. Ajusta
steer_c0, steer_k_left, steer_k_right (pct = c0 + k·δ por lado) y te imprime
las líneas para rebe/config/vehicle.yaml. No edita el yaml: tú lo copias.

Pruebas (cada una espera tu Enter; mientras espera, la Jetson sigue mandando
volante fijo + freno, igual que lo haría el Master):
    1.2      volante a 3 posiciones: medido (fb.dir) y δ del EKF siguen al comando
    deadman  soltar CH3 / bajar CH5 -> falla detectada
    1.7      la falla sigue aunque se vuelva a habilitar, hasta clear_fault()
    1.5      (opcional) desconectar el nodo de dirección -> "fb.dir sin medición"
    1.4      desconectar el USB -> la Jetson lo detecta en < 0.3 s (ES LA ÚLTIMA)

Bitácora JSONL (1.8) y resumen en ~/bitacoras_banco/.
Ctrl+C en cualquier momento: paro seguro (freno 100, motor 0, 210=1).

Con firmware v3.1 el Feather NO protege si el radio se pierde en modo SERIAL;
por eso este script vigila la telemetría y manda paro seguro si radio.vivo=0.
"""
from __future__ import annotations

import argparse
import grp
import json
import os
import select
import statistics
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # raíz del repo (rebe/)

THROTTLE = 0          # NUNCA se manda acelerador en esta prueba
LOG_DIR = Path.home() / "bitacoras_banco"


# ============================================================ verificación previa
class Checklist:
    def __init__(self):
        self.items = []

    def add(self, nombre, ok, detalle="", critico=True):
        self.items.append((nombre, ok, detalle, critico))
        marca = "OK   " if ok else ("FALTA" if critico else "AVISO")
        print(f"  [{marca}] {nombre}" + (f" — {detalle}" if detalle else ""))

    @property
    def ok(self):
        return all(ok for _, ok, _, crit in self.items if crit)


def verificar(puerto: str, segundos: float = 3.0):
    """Checklist SOLO DE LECTURA (no le manda nada al Feather). Devuelve (ok, última telemetría)."""
    print("\n=== Verificación previa (solo lectura) ===")
    c = Checklist()

    # 1. software
    try:
        import numpy  # noqa: F401
        import osqp  # noqa: F401
        import serial  # noqa: F401
        from rebe.config import load_default_params
        from rebe.control.hardware import InterpreterSerial  # noqa: F401
        from rebe.control.link_monitor import LinkParams, parse_line  # noqa: F401
        from rebe.control.master import MasterController  # noqa: F401
        c.add("Python: numpy, osqp, pyserial y rebe importan", True)
    except Exception as exc:
        c.add("Python: numpy, osqp, pyserial y rebe importan", False, repr(exc))
        return False, None

    try:
        P = load_default_params()
        m = P.mapping
        c.add("Parámetros cargan", True, f"puerto en vehicle.yaml: {P.hardware.port}, centro volante steer_c0={m.steer_c0}")
        if P.hardware.port != puerto:
            c.add("vehicle.yaml apunta al mismo puerto", False, f"{P.hardware.port} != {puerto}", critico=False)
    except Exception as exc:
        c.add("Parámetros cargan", False, repr(exc))
        return False, None

    # 2. puerto y permisos
    existe = os.path.exists(puerto)
    c.add(f"{puerto} existe", existe, os.path.realpath(puerto) if existe else "¿Feather conectado? ¿regla udev?")
    if not existe:
        return False, None
    c.add("Permiso de lectura/escritura en el puerto", os.access(puerto, os.R_OK | os.W_OK),
          "usuario en grupo dialout (cerrar sesión después de usermod)")
    try:
        en_dialout = grp.getgrnam("dialout").gr_gid in os.getgroups()
    except KeyError:
        en_dialout = False
    c.add("Usuario en grupo dialout", en_dialout, critico=False)
    try:
        mm = subprocess.run(["systemctl", "is-active", "ModemManager"], capture_output=True, text=True).stdout.strip()
    except Exception:
        mm = "desconocido"
    c.add("ModemManager desactivado", mm != "active", f"estado: {mm}", critico=False)

    # 3. telemetría (sin escribir nada)
    import serial
    from rebe.control.link_monitor import parse_line
    try:
        ser = serial.Serial(puerto, 115200, timeout=0.1, exclusive=True)
    except serial.SerialException as exc:
        c.add("Puerto libre (nadie más lo tiene abierto)", False, f"{exc} — cierra Master/cat/miniterm")
        return False, None
    c.add("Puerto libre y abierto en modo exclusivo (1.1)", True)
    buf, tels, malas = "", [], 0
    t_end = time.monotonic() + segundos
    while time.monotonic() < t_end:
        buf += ser.read(4096).decode("utf-8", "ignore")
        *lineas, buf = buf.split("\n")
        for ln in lineas:
            d = parse_line(ln)
            if d is not None:
                tels.append(d)
            elif ln.strip().startswith("{"):
                malas += 1
    ser.close()
    c.add("Telemetría JSON llega", len(tels) >= 5, f"{len(tels)} líneas en {segundos:g} s, {malas} inválidas")
    if len(tels) < 5:
        return False, None
    dt = [b["t"] - a["t"] for a, b in zip(tels, tels[1:])]
    c.add("Periodo de telemetría", True, f"media {statistics.mean(dt):.0f} ms (la prueba pedirá TEL 50)", critico=False)
    last = tels[-1]
    fb, radio, rc = last.get("fb", {}), last.get("radio", {}), last.get("rc", {})
    c.add("CAN del Feather funcionando", last.get("can", {}).get("ok") == 1)
    e_dir = (fb.get("dir") or {}).get("edad", -1)
    e_brk = (fb.get("brk") or {}).get("edad", -1)
    c.add("Nodo de dirección responde (fb.dir reciente)", 0 <= e_dir <= 300, f"edad {e_dir} ms")
    c.add("Nodo de freno responde (fb.brk reciente)", 0 <= e_brk <= 300, f"edad {e_brk} ms")
    c.add("Control RC encendido y enlazado", radio.get("vivo") == 1 and radio.get("fs") == 0,
          f"radio.vivo={radio.get('vivo')} fs={radio.get('fs')} — sin radio el deadman NO protege en SERIAL (v3.1)")
    c.add("Deadman habilitado (CH3 y CH5 en posición de manejar)", rc.get("en") == 1,
          f"rc.en={rc.get('en')} — sostén el deadman durante la prueba", critico=False)
    ch = radio.get("ch") or []
    if len(ch) > 3 and radio.get("vivo") == 1:
        ch4 = round((ch[3] - 172) * 200 / (1811 - 172) - 100)
        c.add("CH4 del control en SERIAL (-100)", ch4 <= -50,
              f"CH4={ch4:+d} — en 0 (RC) el Feather puede regresar a RC; ponlo en -100", critico=False)
    if "wd" in last:
        c.add("Firmware", True, f"v{last.get('fw', '3.2')} con watchdog serial", critico=False)
    else:
        c.add("Firmware", True, "v3.1 sin watchdog: en la prueba de USB el Feather seguirá con el último comando",
              critico=False)

    # 4. bitácora
    try:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        (LOG_DIR / ".prueba").write_text("ok")
        (LOG_DIR / ".prueba").unlink()
        c.add(f"Carpeta de bitácoras escribible ({LOG_DIR})", True)
    except Exception as exc:
        c.add("Carpeta de bitácoras escribible", False, repr(exc))

    print("=== " + ("TODO LO CRÍTICO ESTÁ LISTO" if c.ok else "FALTAN COSAS CRÍTICAS (ver FALTA arriba)") + " ===\n")
    return c.ok, last


# ============================================================ banco
class Banco:
    def __init__(self, hw, master, freno: int, amplitud: int):
        import numpy as np
        from rebe.control.mapping import ActuatorCommand
        from rebe.frenet import DELTA
        self.np, self.AC, self.DELTA = np, ActuatorCommand, DELTA
        self.hw, self.m = hw, master
        self.freno, self.amp = int(freno), int(amplitud)
        self.c0 = int(round(master.p.mapping.steer_c0))
        self.t0 = time.monotonic()
        self.sp = self.c0
        self.fault_t = None
        self._radio_mal_desde = None
        self._last_print = 0.0
        self.quiet = False            # no reescribir la línea de estado mientras escribes un valor
        self.resultados = []

    # ---------------------------------------------------------------- envío
    def cmd(self, sp: int):
        sp = int(max(0, min(100, sp)))
        return self.AC(sp, self.freno, THROTTLE, 1, 0, float(self.m.mapper.steer_delta(sp)), 0.0, "banco")

    def tick(self):
        now = time.monotonic()
        t = now - self.t0
        c = self.cmd(self.sp)
        assert c.throttle_pct == 0
        self.hw.send(c)
        # 1.2: mismo camino que usa el Master en step(); aquí NO se llama master.step()
        self.m._ingest_hw_feedback(t)
        self.m.ekf.predict_to(t)
        self.m.ekf.set_command(self.np.array([c.delta_eff, 0.0]))
        if self.hw.fault is not None and self.fault_t is None:
            self.fault_t = now
        # firmware v3.1 no frena si se pierde el radio en SERIAL: lo hace la Jetson
        tel = self.hw.telemetry or {}
        radio_ok = (tel.get("radio") or {}).get("vivo") == 1
        if not radio_ok:
            self._radio_mal_desde = self._radio_mal_desde or now
            if now - self._radio_mal_desde > 0.3 and self.hw.fault is None:
                self.hw.emergency_stop()
                self.hw.fault = "banco: radio RC perdido (paro seguro mandado por la Jetson)"
        else:
            self._radio_mal_desde = None
        if not self.quiet and now - self._last_print > 0.5:
            self._last_print = now
            print("\r" + self.estado(), end="", flush=True)

    def estado(self) -> str:
        fbk = self.hw.read_feedback() or {}
        raw = fbk.get("raw") or {}
        tx = raw.get("tx", {})
        fdir = fbk.get("steer_meas_pct")
        d_med = self.m.mapper.steer_delta(fdir) if fdir is not None else float("nan")
        d_ekf = float(self.m.ekf.x[self.DELTA])
        f = self.hw.fault
        return (f"cmd {self.sp:3d} | tx.dir {tx.get('dir')} fb.dir {fdir} | freno tx {tx.get('brk')} "
                f"fb {fbk.get('brake_meas_pct')} | δ med {d_med:+.3f} ekf {d_ekf:+.3f} | "
                f"radio {(raw.get('radio') or {}).get('vivo')} rc.en {(raw.get('rc') or {}).get('en')} | "
                f"falla: {f if f else '-'}        ")

    # ---------------------------------------------------------------- espera
    def esperar(self, hasta=None, timeout=None):
        """Sigue mandando a 20 Hz. Regresa ('enter', texto) | ('evento', None) | ('timeout', None)."""
        t_end = None if timeout is None else time.monotonic() + timeout
        while True:
            self.tick()
            r, _, _ = select.select([sys.stdin], [], [], 0)
            if r:
                return "enter", sys.stdin.readline().strip().lower()
            if hasta is not None and hasta():
                return "evento", None
            if t_end is not None and time.monotonic() > t_end:
                return "timeout", None
            time.sleep(0.05)

    def pedir(self, msg):
        print("\n\n>>> " + msg)
        return self.esperar()

    def registrar(self, prueba, ok, detalle):
        estado = "OK" if ok is True else ("SALTADA" if ok is None else "FALLA")
        self.resultados.append({"prueba": prueba, "resultado": estado, "detalle": detalle})
        print(f"\n    -> {prueba}: {estado} — {detalle}")

    def limpiar(self):
        self.hw.clear_fault()
        self.fault_t = None
        self.esperar(timeout=1.0)
        return self.hw.fault is None

    def estado_limpio(self, prueba) -> bool:
        """Cada prueba empieza SIN falla; si la anterior dejó una, se limpia o se aborta."""
        self.fault_t = None
        if self.hw.fault is None:
            return True
        k, txt = self.pedir(f"Antes de '{prueba}' hay una falla enganchada: {self.hw.fault}\n"
                            "    Corrige la causa y presiona Enter para limpiarla ('s' + Enter para saltar la prueba).")
        if txt == "s":
            self.registrar(prueba, None, "saltada (había una falla previa)")
            return False
        if self.limpiar():
            return True
        self.registrar(prueba, None, f"no se corrió: la falla no se limpia ({self.hw.fault})")
        return False

    # ---------------------------------------------------------------- pruebas
    def prueba_volante(self):
        if not self.estado_limpio("1.2 volante medido -> EKF"):
            return
        from rebe.control.link_monitor import LinkParams
        tol = LinkParams().servo_tol
        acc0 = self.m.ekf.stats["steering_fb"]["accepted"]
        rej0 = self.m.ekf.stats["steering_fb"]["rejected"]
        filas, ok = [], True
        for sp in (self.c0, self.c0 - self.amp, self.c0 + self.amp, self.c0):
            self.sp = sp
            print(f"\n  volante -> {sp}")
            self.esperar(timeout=4.0)          # el servo real va a ~30-35 %/s
            fbk = self.hw.read_feedback() or {}
            fdir = fbk.get("steer_meas_pct")
            if self.hw.fault or fdir is None:
                ok = False
                filas.append({"cmd": sp, "fb": fdir, "falla": self.hw.fault})
                break
            d_med = float(self.m.mapper.steer_delta(fdir))
            d_ekf = float(self.m.ekf.x[self.DELTA])
            fila = {"cmd": sp, "fb": fdir, "err_pct": abs(fdir - sp), "delta_med": round(d_med, 4),
                    "delta_ekf": round(d_ekf, 4), "err_rad": round(abs(d_ekf - d_med), 4)}
            filas.append(fila)
            ok &= fila["err_pct"] <= tol and fila["err_rad"] < 0.05
        acc = self.m.ekf.stats["steering_fb"]["accepted"] - acc0
        rej = self.m.ekf.stats["steering_fb"]["rejected"] - rej0
        gated = any(e[1] == "steering_fb_gated" for e in self.m.events)
        ok &= acc > 0 and not gated
        self.registrar("1.2 volante medido -> EKF", ok,
                       f"{filas}; EKF aceptó {acc}, rechazó {rej}" + ("; steering_fb_gated (¿calibrar mapa?)" if gated else ""))
        self.sp = self.c0

    def prueba_deadman(self):
        if not self.estado_limpio("deadman"):
            return
        k, txt = self.pedir("DEADMAN: presiona Enter y LUEGO suelta el CH3 (o baja el CH5). "
                            "Se esperan hasta 15 s. ('s' + Enter para saltar)")
        if txt == "s":
            self.registrar("deadman", None, "saltada")
            return
        print("    ... suelta el deadman ahora")
        t0 = time.monotonic()
        self.esperar(hasta=lambda: self.hw.fault is not None, timeout=15.0)
        if self.hw.fault is None:
            self.registrar("deadman", False, "no se detectó falla al soltar el deadman")
            return
        if "emergencia" not in self.hw.fault:
            self.registrar("deadman", False, f"saltó otra falla, no la del deadman: {self.hw.fault}")
            return
        self.registrar("deadman", True, f"falla detectada: {self.hw.fault} ({time.monotonic() - t0:.2f} s después del aviso)")

        self.pedir("1.7: vuelve a HABILITAR el deadman y presiona Enter.")
        self.esperar(timeout=1.5)
        sigue = self.hw.fault is not None
        self.registrar("1.7 falla enganchada", sigue, "la falla sigue tras habilitar" if sigue else "se limpió sola (MAL)")
        self.pedir("Presiona Enter para limpiar la falla (clear_fault).")
        limpia = self.limpiar()
        self.registrar("1.7 clear_fault()", limpia, "enlace sano otra vez" if limpia else f"vuelve a fallar: {self.hw.fault}")

    def prueba_nodo_direccion(self):
        if not self.estado_limpio("1.5 nodo de dirección sin medición"):
            return
        k, txt = self.pedir("1.5 (OPCIONAL): presiona Enter y LUEGO desconecta la alimentación o el conector CAN "
                            "del NODO DE DIRECCIÓN. ('s' + Enter para saltarla)")
        if txt == "s":
            self.registrar("1.5 nodo de dirección sin medición", None, "saltada")
            return
        t0 = time.monotonic()
        self.esperar(hasta=lambda: self.hw.fault is not None, timeout=10.0)
        f = self.hw.fault
        ok = f is not None and "fb.dir" in f
        self.registrar("1.5 nodo de dirección sin medición", ok,
                       f"{f} ({time.monotonic() - t0:.2f} s)" if f else "no se detectó en 10 s")
        self.pedir("Reconecta el nodo de dirección y presiona Enter (se limpia la falla).")
        self.esperar(timeout=1.0)
        limpia = self.limpiar()
        self.registrar("1.5 recuperación", limpia, "ok" if limpia else f"sigue: {self.hw.fault}")

    def calibrar_volante(self, puntos):
        np = self.np
        print("\n=== Calibración del volante ===\n"
              "En cada punto: espera a que el volante se detenga, mide el ángulo de la rueda respecto al eje\n"
              "del carro (IZQUIERDA = positivo, DERECHA = negativo, en GRADOS) y escríbelo + Enter.\n"
              "Dos ruedas: 'izq,der' (se promedian). 's' salta el punto, 'q' termina.")
        datos = []
        for sp in puntos:
            self.sp = sp
            self.esperar(timeout=2.5)
            while True:
                fbk = self.hw.read_feedback() or {}
                print(f"\n\n>>> volante mandado {sp} %, medido fb.dir {fbk.get('steer_meas_pct')} %. Ángulo [°]: ",
                      end="", flush=True)
                self.quiet = True
                k, txt = self.esperar()
                self.quiet = False
                if self.hw.fault:
                    print(f"    falla: {self.hw.fault} — se detiene la calibración")
                    return self._resultado_calibracion(datos)
                if txt in ("s", "q"):
                    break
                try:
                    vals = [float(v) for v in txt.replace(" ", "").split(",") if v]
                    if not vals:
                        raise ValueError
                except ValueError:
                    print("    no entendí; escribe un número (p. ej. 12.5), 'izq,der', 's' o 'q'")
                    continue
                fb_pct = (self.hw.read_feedback() or {}).get("steer_meas_pct")
                ang = float(np.mean(vals))
                datos.append({"cmd": sp, "fb": fb_pct, "grados": round(ang, 3), "medidas": vals})
                print(f"    guardado: cmd {sp} %, fb {fb_pct} %, {ang:+.2f}°")
                break
            if txt == "q":
                break
        self.sp = self.c0
        self.esperar(timeout=1.5)
        return self._resultado_calibracion(datos)

    def _resultado_calibracion(self, datos):
        np = self.np
        m = self.m.p.mapping
        res = {"datos": datos, "antes": {"steer_c0": m.steer_c0, "steer_k_left": m.steer_k_left,
                                          "steer_k_right": m.steer_k_right}}
        izq = [d for d in datos if d["grados"] > 0.5]
        der = [d for d in datos if d["grados"] < -0.5]
        if len(datos) < 3 or not izq or not der:
            print("\nPocos puntos (hace falta al menos uno a cada lado y el centro): no se calculan coeficientes.")
            res["ok"] = False
            return res
        # el ajuste usa la posición MEDIDA (fb.dir) si existe: el feedback y el comando comparten escala
        x = np.array([d["fb"] if d["fb"] is not None else d["cmd"] for d in datos], float)
        dl = np.radians([d["grados"] for d in datos])
        A = np.column_stack([np.ones_like(dl), np.maximum(dl, 0.0), np.minimum(dl, 0.0)])
        (c0, kl, kr), *_ = np.linalg.lstsq(A, x, rcond=None)
        pred = A @ np.array([c0, kl, kr])
        resid = x - pred
        res.update(ok=bool(kl < 0 and kr < 0), steer_c0=round(float(c0), 2), steer_k_left=round(float(kl), 1),
                   steer_k_right=round(float(kr), 1), residuo_max_pct=round(float(np.max(np.abs(resid))), 2))
        print("\n=== Resultado de la calibración ===")
        print(f"  {'cmd':>4} {'fb':>5} {'grados':>8} {'ajuste %':>9} {'residuo':>8}")
        for d, pr, r in zip(datos, pred, resid):
            print(f"  {d['cmd']:>4} {str(d['fb']):>5} {d['grados']:>+8.2f} {pr:>9.1f} {r:>+8.2f}")
        print(f"\n  antes:  steer_c0={m.steer_c0}  steer_k_left={m.steer_k_left}  steer_k_right={m.steer_k_right}")
        print(f"  ahora:  steer_c0={c0:.2f}  steer_k_left={kl:.1f}  steer_k_right={kr:.1f}"
              f"   (residuo máx {res['residuo_max_pct']} %)")
        if not res["ok"]:
            print("  OJO: alguna pendiente salió positiva: revisa el signo (izquierda = positivo) y repite.")
        else:
            print("\n  Para rebe/rebe/config/vehicle.yaml (sección mapping):")
            print(f"    steer_c0: {c0:.2f}\n    steer_k_left: {kl:.1f}\n    steer_k_right: {kr:.1f}")
            ext = [d["grados"] for d in datos]
            print(f"  Ángulos medidos: {max(ext):+.1f}° izquierda, {min(ext):+.1f}° derecha "
                  "(si mediste los topes, ajusta delta_max/delta_min en radianes)")
        return res

    def prueba_usb(self):
        if not self.estado_limpio("1.4 USB desconectado"):
            return False
        k, txt = self.pedir("1.4 (ÚLTIMA): presiona Enter y LUEGO desconecta el cable USB del Feather. "
                            "('s' + Enter para saltar)")
        if txt == "s":
            self.registrar("1.4 USB desconectado", None, "saltada")
            return False
        self.esperar(hasta=lambda: self.hw.fault is not None, timeout=15.0)
        if self.hw.fault is None:
            self.registrar("1.4 USB desconectado", False, "no se detectó en 15 s")
            return True
        t_rx = self.hw.telemetry_rx or self.fault_t
        det = max(0.0, self.fault_t - t_rx)
        self.registrar("1.4 USB desconectado", det < 0.3,
                       f"{self.hw.fault}; detectado {det * 1000:.0f} ms después de la última telemetría (meta < 300 ms)")
        print("\n    NOTA: con firmware v3.1 el Feather sigue aplicando el ÚLTIMO comando "
              f"(volante {self.sp}, freno {self.freno}, motor 0). Verifica que el freno siga puesto.")
        return True


# ============================================================ main
def main():
    ap = argparse.ArgumentParser(description="Prueba en banco Fase 1 (sin acelerador)")
    ap.add_argument("--puerto", default="/dev/interprete")
    ap.add_argument("--solo-verificar", action="store_true", help="solo el checklist, no manda nada")
    ap.add_argument("--freno", type=int, default=100, help="freno durante toda la prueba [%%]")
    ap.add_argument("--amplitud", type=int, default=20, help="puntos de volante a cada lado del centro")
    ap.add_argument("--calibrar-volante", action="store_true", help="calibra el mapa % <-> δ (no corre las pruebas)")
    ap.add_argument("--puntos", default="55,45,35,25,65,75,85",
                    help="porcentajes de volante para calibrar (empieza por el centro)")
    a = ap.parse_args()

    ok, _ = verificar(a.puerto)
    if a.solo_verificar:
        sys.exit(0 if ok else 1)
    if not ok:
        print("No se corren las pruebas: corrige lo marcado como FALTA.")
        sys.exit(1)

    print("Antes de mandar comandos confirma:\n"
          "  - carro LEVANTADO, ruedas sin tocar el piso\n"
          "  - control RC encendido, una persona con el deadman en la mano\n"
          "  - botón de paro físico al alcance, manos lejos de ruedas y volante\n"
          "  - el motor NO se usará (acelerador 0, freno puesto); solo se mueve el volante")
    if input("Escribe SI para continuar: ").strip().upper() != "SI":
        print("Cancelado.")
        return

    from rebe.config import load_default_params
    from rebe.control.hardware import InterpreterSerial
    from rebe.control.link_monitor import LinkParams
    from rebe.control.master import MasterController

    P = load_default_params()
    P.hardware.port = a.puerto
    stamp = time.strftime("%Y%m%d_%H%M%S")
    pref = "calibracion_volante" if a.calibrar_volante else "fase1"
    log = LOG_DIR / f"{pref}_{stamp}.jsonl"
    hw = InterpreterSerial(P.hardware, link_params=LinkParams(log_path=str(log)))
    master = MasterController(P, hw)          # solo se usa su EKF (1.2); NO se llama step()
    banco = None
    usb_hecho = False
    try:
        hw.open()
        banco = Banco(hw, master, a.freno, a.amplitud)
        print(f"\nEnlace abierto. Bitácora: {log}")
        banco.esperar(timeout=1.0)
        tel = hw.telemetry or {}
        if tel.get("modo") != "SERIAL":
            textos = [l for l in hw.rx_lines if "MODE" in l or "ERR" in l][-5:]
            print(f"\n\nEl Feather NO entró a modo SERIAL (modo={tel.get('modo')!r}, usb={tel.get('usb')}). "
                  f"Respuestas: {textos or 'ninguna'}.\nPon el CH4 del control en -100 (SERIAL) y vuelve a correr.")
            return
        banco.pedir("Volante al centro con freno puesto. Revisa que todo esté quieto y presiona Enter para empezar.")
        banco.esperar(timeout=0.6)                 # deja que el monitor vea el estado del Feather
        if hw.fault and "watchdog" in hw.fault:
            print("\n\nEl watchdog del Feather quedó disparado de la sesión anterior: es lo normal al cerrar\n"
                  "el programa (firmware v3.3 solo lo limpia el operador).")
        if hw.fault and not banco.estado_limpio("arranque"):
            pass
        elif hw.fault:
            banco.registrar("arranque", False, hw.fault)
        elif a.calibrar_volante:
            puntos = [int(v) for v in a.puntos.split(",") if v.strip()]
            cal = banco.calibrar_volante(puntos)
            (LOG_DIR / f"{pref}_{stamp}_resultado.json").write_text(json.dumps(cal, indent=2, ensure_ascii=False))
            print(f"\nResultado guardado en {LOG_DIR / f'{pref}_{stamp}_resultado.json'}")
        else:
            banco.prueba_volante()
            banco.prueba_deadman()
            banco.prueba_nodo_direccion()
            usb_hecho = banco.prueba_usb()
    except KeyboardInterrupt:
        print("\nCtrl+C: paro seguro.")
    finally:
        try:
            hw.close()                         # manda paro seguro (si el USB sigue conectado)
        except Exception:
            pass
        if banco is not None and banco.resultados:
            resumen = LOG_DIR / f"{pref}_{stamp}_resumen.json"
            resumen.write_text(json.dumps(banco.resultados, indent=2, ensure_ascii=False))
            print("\n\n=== RESUMEN ===")
            for r in banco.resultados:
                print(f"  {r['resultado']:8s} {r['prueba']}")
            print(f"Resumen: {resumen}\nBitácora: {log}")
        if usb_hecho:
            print("Reconecta el USB del Feather antes de volver a correr cualquier cosa.")


if __name__ == "__main__":
    main()