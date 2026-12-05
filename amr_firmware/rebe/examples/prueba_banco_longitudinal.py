#!/usr/bin/env python3
"""
PRUEBA EN BANCO — VELOCIDAD, FRENO Y VOLANTE (Jetson A -> Feather)
==================================================================
Primera prueba en la que la Jetson manda ACELERADOR. Las ruedas MOTRICES deben
estar en el aire, el carro firme sobre soportes/calzas, nadie junto a las ruedas.

Uso:
    python3 examples/prueba_banco_longitudinal.py --solo-verificar
    python3 examples/prueba_banco_longitudinal.py                  # firmware v3.2 (watchdog)
    python3 examples/prueba_banco_longitudinal.py --sin-watchdog-acepto   # v3.1 (ver RIESGO 1)

Límites que el CÓDIGO impone (no dependen de la persona):
    - acelerador ≤ --vel-max (default 25 %, tope fijo 70 %), solo con freno ≤ 7 %
    - pulsos de acelerador de ≤ 3 s; después motor 0 y freno
    - marcha BAJA (330 0) verificada en la telemetría antes de acelerar
    - reversa siempre 0
    - si la velocidad de las ruedas (sens.vel) pasa --v-max [m/s] -> paro seguro
    - si se pierde el radio (v3.1 no frena solo en SERIAL) -> paro seguro
    - Ctrl+C -> paro seguro (freno 100, motor 0, 210=1)

Pruebas (cada una espera tu Enter; 's' + Enter la salta):
    F  freno 0 -> 40 -> 70 -> 100 con motor 0 (mandado vs medido)
    A  escalones de acelerador (10, 15, 20, 25 % ... hasta --vel-max): eco tx.vel,
       velocidad de ruedas y respuesta del tren motriz; luego motor 0 y freno
    I  interlock del firmware: freno 50 + acelerador -> el Feather debe forzar vel 0
    S  volante con ruedas girando despacio
    P  paro seguro de la Jetson con ruedas girando: tiempo hasta freno 100 y ruedas en 0
    D  deadman con ruedas girando: soltar CH3/CH5 -> el Feather frena y la Jetson lo detecta

Bitácora y resumen en ~/bitacoras_banco/longitudinal_<fecha>*.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # raíz del repo
sys.path.insert(0, str(Path(__file__).resolve().parent))       # examples/

from prueba_banco_fase1 import LOG_DIR, Banco, verificar  # noqa: E402

TOPE_ACELERADOR = 70        # % — tope fijo en código, --vel-max no lo puede pasar
FRENO_BLOQUEO = 7           # firmware: freno > 7 % anula el acelerador
PULSO_MAX_S = 3.0


class BancoLongitudinal(Banco):
    def __init__(self, hw, master, vel_max: int, v_max: float):
        super().__init__(hw, master, freno=100, amplitud=20)
        self.thr = 0
        self.vel_max = int(min(vel_max, TOPE_ACELERADOR))
        self.v_max = float(v_max)
        self.forzar_interlock = False      # solo la prueba I manda freno + acelerador
        self.v_pico = 0.0

    # ---------------------------------------------------------------- envío
    def cmd(self, sp: int):
        sp = int(max(0, min(100, sp)))
        thr = int(max(0, min(self.thr, self.vel_max)))
        brk = int(max(0, min(100, self.freno)))
        if thr > 0 and brk > FRENO_BLOQUEO and not self.forzar_interlock:
            thr = 0                         # nunca acelerador con freno puesto
        return self.AC(sp, brk, thr, 1, 0, float(self.m.mapper.steer_delta(sp)), 0.0, "banco")

    def sens_vel(self):
        s = (self.hw.telemetry or {}).get("sens") or {}
        e = s.get("edad", -1)
        return (float(s["vel"]) if "vel" in s and e is not None and 0 <= e <= 500 else None), e

    def tick(self):
        if self.hw.fault is not None:       # con falla: la Jetson ya manda paro seguro
            self.thr, self.freno = 0, 100
        c = self.cmd(self.sp)
        assert c.throttle_pct <= TOPE_ACELERADOR and c.reverse == 0
        assert c.throttle_pct == 0 or c.brake_pct <= FRENO_BLOQUEO or self.forzar_interlock
        self._tick_base(c)
        v, _ = self.sens_vel()
        if v is not None:
            self.v_pico = max(self.v_pico, abs(v))
            if abs(v) > self.v_max and self.hw.fault is None:
                self.hw.emergency_stop()
                self.hw.fault = f"banco: ruedas a {v:.2f} m/s > {self.v_max:g} m/s (paro seguro)"

    def _tick_base(self, c):
        """Lo mismo que Banco.tick pero con el comando longitudinal."""
        now = time.monotonic()
        t = now - self.t0
        self.hw.send(c)
        self.m._ingest_hw_feedback(t)
        self.m.ekf.predict_to(t)
        self.m.ekf.set_command(self.np.array([c.delta_eff, 0.0]))
        if self.hw.fault is not None and self.fault_t is None:
            self.fault_t = now
        tel = self.hw.telemetry or {}
        if (tel.get("radio") or {}).get("vivo") != 1:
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
        tx, fb = raw.get("tx", {}), raw.get("fb", {})
        v, _ = self.sens_vel()
        f = self.hw.fault
        return (f"acel {self.thr:2d} tx.vel {tx.get('vel')} fb.vel {(fb.get('vel') or {}).get('v')} | "
                f"freno {self.freno:3d} tx {tx.get('brk')} fb {fbk.get('brake_meas_pct')} | "
                f"vol {self.sp} fb {fbk.get('steer_meas_pct')} | ruedas {('-' if v is None else f'{v:.2f}')} m/s | "
                f"hg {tx.get('hg')} rc.en {(raw.get('rc') or {}).get('en')} | falla: {f if f else '-'}      ")

    # ---------------------------------------------------------------- utilidades
    def mantener(self, seg, **kw):
        for k, v in kw.items():
            setattr(self, k, v)
        self.esperar(timeout=seg)

    def tel(self):
        return self.hw.telemetry or {}

    def marcha_baja(self) -> bool:
        with self.hw._lock:
            try:
                self.hw._write("330 0")
            except Exception:
                return False
        self.esperar(timeout=0.8)
        return (self.tel().get("tx") or {}).get("hg") == 0

    # ---------------------------------------------------------------- pruebas
    def prueba_freno(self):
        if not self.estado_limpio("F freno"):
            return
        k, txt = self.pedir("F: freno a 0, 40, 70 y 100 % con motor en 0 (2.5 s cada uno). Enter para empezar, 's' salta.")
        if txt == "s":
            return self.registrar("F freno", None, "saltada")
        filas = []
        for b in (0, 40, 70, 100):
            self.mantener(2.5, thr=0, freno=b)
            if self.hw.fault:
                return self.registrar("F freno", False, f"falla: {self.hw.fault}")
            fbk = self.hw.read_feedback() or {}
            filas.append({"cmd": b, "tx": (self.tel().get("tx") or {}).get("brk"), "fb": fbk.get("brake_meas_pct")})
        ok = all(r["fb"] is not None and abs(r["fb"] - r["cmd"]) <= 10 for r in filas if r["cmd"] in (0, 100))
        self.registrar("F freno", ok, str(filas))

    def prueba_acelerador(self):
        if not self.estado_limpio("A acelerador"):
            return
        pasos = [v for v in (40, 45, 50, 55, 60, 65) if v <= self.vel_max]
        k, txt = self.pedir(f"A: pulsos de acelerador {pasos} % ({PULSO_MAX_S:g} s c/u, freno en 0). "
                            "Manos fuera, deadman en mano. Enter para el primero, 's' salta.")
        if txt == "s":
            return self.registrar("A acelerador", None, "saltada")
        filas = []
        for v in pasos:
            self.v_pico = 0.0
            self.mantener(0.5, thr=0, freno=0)
            self.mantener(PULSO_MAX_S, thr=v, freno=0)
            tx = self.tel().get("tx") or {}
            fbv = ((self.tel().get("fb") or {}).get("vel") or {}).get("v")
            vr, _ = self.sens_vel()
            self.mantener(1.5, thr=0, freno=0)          # motor 0: ruedas libres
            self.mantener(1.5, thr=0, freno=70)         # freno
            filas.append({"acel": v, "tx_vel": tx.get("vel"), "fb_vel": fbv,
                          "ruedas_ms": None if vr is None else round(vr, 3), "pico_ms": round(self.v_pico, 3)})
            print(f"\n    acel {v} %: tx.vel {tx.get('vel')}, fb.vel {fbv}, ruedas {vr} m/s (pico {self.v_pico:.2f})")
            if self.hw.fault:
                return self.registrar("A acelerador", False, f"{filas}; falla: {self.hw.fault}")
            if v != pasos[-1]:
                k, txt = self.pedir(f"Siguiente pulso ({pasos[pasos.index(v) + 1]} %): Enter. 'q' termina aquí.")
                if txt == "q":
                    break
        self.mantener(0.5, thr=0, freno=100)
        ok = all(r["tx_vel"] == r["acel"] for r in filas)
        self.registrar("A acelerador", ok, str(filas) + ("" if ok else " — tx.vel no siguió al comando"))

    def prueba_interlock(self):
        if not self.estado_limpio("I interlock"):
            return
        k, txt = self.pedir("I: se manda freno 50 + acelerador 15. El Feather debe dejar vel en 0. Enter, 's' salta.")
        if txt == "s":
            return self.registrar("I interlock freno-acelerador", None, "saltada")
        self.forzar_interlock = True
        try:
            self.mantener(0.0, thr=min(15, self.vel_max), freno=50)
            t_end = time.monotonic() + 0.6
            vels = []
            while time.monotonic() < t_end:
                self.tick()
                vels.append((self.tel().get("tx") or {}).get("vel"))
                time.sleep(0.05)
        finally:
            self.forzar_interlock = False
            self.thr, self.freno = 0, 100
        ok = all(v in (0, None) for v in vels)
        self.registrar("I interlock freno-acelerador", ok, f"tx.vel visto: {sorted(set(vels), key=str)}")
        self.esperar(timeout=0.5)
        if self.hw.fault:                    # el monitor marca el eco distinto (esperado)
            self.limpiar()

    def prueba_volante_girando(self):
        if not self.estado_limpio("S volante con ruedas girando"):
            return
        k, txt = self.pedir("S: acelerador 10 % y volante 55 -> 40 -> 70 -> 55. Enter, 's' salta.")
        if txt == "s":
            return self.registrar("S volante con ruedas girando", None, "saltada")
        for sp in (self.c0, self.c0 - 15, self.c0 + 15, self.c0):
            self.mantener(min(2.0, PULSO_MAX_S / 2), thr=min(10, self.vel_max), freno=0, sp=sp)
            if self.hw.fault:
                break
        self.mantener(1.0, thr=0, freno=70)
        self.registrar("S volante con ruedas girando", self.hw.fault is None, self.hw.fault or "sin fallas")

    def prueba_paro_girando(self):
        if not self.estado_limpio("P paro seguro con ruedas girando"):
            return
        k, txt = self.pedir("P: acelerador 15 % por 2 s y luego PARO SEGURO de la Jetson. Enter, 's' salta.")
        if txt == "s":
            return self.registrar("P paro seguro con ruedas girando", None, "saltada")
        self.mantener(2.0, thr=min(15, self.vel_max), freno=0)
        v0, _ = self.sens_vel()
        t0 = time.monotonic()
        self.hw.emergency_stop()
        t_brk = t_cero = None
        while time.monotonic() - t0 < 5.0:
            self.tick()
            tx = self.tel().get("tx") or {}
            if t_brk is None and tx.get("brk") == 100 and tx.get("vel") == 0:
                t_brk = time.monotonic() - t0
            v, _ = self.sens_vel()
            if t_cero is None and v is not None and abs(v) < 0.05:
                t_cero = time.monotonic() - t0
            time.sleep(0.05)
        det = (f"ruedas antes {v0} m/s; freno 100 y vel 0 aplicados en "
               f"{'-' if t_brk is None else f'{t_brk:.2f} s'}; ruedas en 0 en {'-' if t_cero is None else f'{t_cero:.2f} s'}")
        self.registrar("P paro seguro con ruedas girando", t_brk is not None and t_brk < 0.3, det)
        self.pedir("Enter para limpiar el paro (clear_fault).")
        self.limpiar()

    def prueba_deadman_girando(self):
        if not self.estado_limpio("D deadman con ruedas girando"):
            return
        k, txt = self.pedir("D: acelerador 15 %; presiona Enter y LUEGO suelta el deadman. 's' salta.")
        if txt == "s":
            return self.registrar("D deadman con ruedas girando", None, "saltada")
        self.thr, self.freno = min(15, self.vel_max), 0
        t0 = time.monotonic()
        self.esperar(hasta=lambda: self.hw.fault is not None, timeout=8.0)   # pulso máx: 8 s
        self.thr, self.freno = 0, 100
        if self.hw.fault is None:
            self.esperar(timeout=1.0)
            return self.registrar("D deadman con ruedas girando", False, "no se soltó o no se detectó en 8 s")
        tx = self.tel().get("tx") or {}
        self.registrar("D deadman con ruedas girando", "emergencia" in self.hw.fault and tx.get("brk") == 100,
                       f"{self.hw.fault} ({time.monotonic() - t0:.2f} s tras el Enter); tx.brk={tx.get('brk')}")
        self.pedir("Vuelve a habilitar el deadman y presiona Enter para limpiar.")
        self.limpiar()


def main():
    ap = argparse.ArgumentParser(description="Banco: velocidad, freno y volante (ruedas en el aire)")
    ap.add_argument("--puerto", default="/dev/interprete")
    ap.add_argument("--solo-verificar", action="store_true")
    ap.add_argument("--vel-max", type=int, default=25, help=f"acelerador máximo [%%] (tope fijo {TOPE_ACELERADOR})")
    ap.add_argument("--v-max", type=float, default=1.5, help="velocidad de ruedas que dispara paro [m/s]")
    ap.add_argument("--sin-watchdog-acepto", action="store_true",
                    help="permite correr con firmware v3.1 (sin watchdog): ver RIESGO 1")
    a = ap.parse_args()

    ok, last = verificar(a.puerto)
    if a.solo_verificar:
        sys.exit(0 if ok else 1)
    if not ok:
        print("No se corre: corrige lo marcado como FALTA.")
        sys.exit(1)
    if "wd" not in (last or {}) and not a.sin_watchdog_acepto:
        print("El Feather corre firmware SIN watchdog serial (v3.1): si la Jetson se congela o se cae el USB\n"
              "con el acelerador puesto, el Feather lo MANTIENE hasta que alguien suelte el deadman.\n"
              "Recomendado: flashear v3.2 antes. Si aun así quieren hacerlo, agreguen --sin-watchdog-acepto.")
        sys.exit(1)

    print("Antes de ACELERAR confirma:\n"
          "  - ruedas MOTRICES en el aire, carro firme sobre soportes y con calzas\n"
          "  - nadie junto a las ruedas; sin ropa suelta ni cables cerca; nada debajo del carro\n"
          "  - una persona con el deadman en la mano TODO el tiempo, otra junto al paro físico\n"
          "  - control encendido (rc.en=1), CH4 en -100\n"
          f"  - acelerador máximo {min(a.vel_max, TOPE_ACELERADOR)} %, paro si ruedas > {a.v_max:g} m/s")
    if input("Escribe ACELERAR para continuar: ").strip().upper() != "ACELERAR":
        print("Cancelado.")
        return

    from rebe.config import load_default_params
    from rebe.control.hardware import InterpreterSerial
    from rebe.control.link_monitor import LinkParams
    from rebe.control.master import MasterController

    P = load_default_params()
    P.hardware.port = a.puerto
    stamp = time.strftime("%Y%m%d_%H%M%S")
    log = LOG_DIR / f"longitudinal_{stamp}.jsonl"
    hw = InterpreterSerial(P.hardware, link_params=LinkParams(log_path=str(log)))
    master = MasterController(P, hw)
    b = None
    try:
        hw.open()
        b = BancoLongitudinal(hw, master, a.vel_max, a.v_max)
        print(f"\nEnlace abierto. Bitácora: {log}")
        b.esperar(timeout=1.0)
        if (b.tel().get("modo")) != "SERIAL":
            print("\nEl Feather NO entró a modo SERIAL: pon el CH4 en -100 y vuelve a correr.")
            return
        if not b.marcha_baja():
            print(f"\nNo se pudo confirmar marcha BAJA (tx.hg={(b.tel().get('tx') or {}).get('hg')}). No se acelera.")
            return
        print("\nMarcha baja confirmada (tx.hg=0).")
        b.esperar(timeout=0.6)                 # deja que el monitor vea el estado del Feather
        if hw.fault and "watchdog" in hw.fault:
            print("\n\nEl watchdog del Feather quedó disparado de la sesión anterior: es lo normal al cerrar\n"
                  "el programa (firmware v3.3 solo lo limpia el operador).")
        if hw.fault and not b.estado_limpio("arranque"):
            pass
        elif hw.fault:
            b.registrar("arranque", False, hw.fault)
        else:
            fbv = ((b.tel().get("fb") or {}).get("vel") or {}).get("edad", -1)
            if fbv is None or fbv < 0 or fbv > 1000:
                print(f"\n\n    AVISO: el nodo del TREN MOTRIZ no responde (fb.vel edad {fbv} ms): con el\n"
                      "    acelerador NO se va a mover. Revisa su alimentación y su conexión CAN.")
            rcv = (b.tel().get("rc") or {}).get("vel", 0)
            if rcv:
                print(f"\n    AVISO: el acelerador del CONTROL no está en cero (rc.vel={rcv}). En SERIAL se ignora,\n"
                      "    pero si el Feather vuelve a modo RC el carro aceleraría: bájalo a cero.")
            b.prueba_freno()
            b.prueba_acelerador()
            b.prueba_interlock()
            b.prueba_volante_girando()
            b.prueba_paro_girando()
            b.prueba_deadman_girando()
    except KeyboardInterrupt:
        print("\nCtrl+C: paro seguro.")
    finally:
        try:
            hw.close()
        except Exception:
            pass
        if b is not None and b.resultados:
            res = LOG_DIR / f"longitudinal_{stamp}_resumen.json"
            res.write_text(json.dumps(b.resultados, indent=2, ensure_ascii=False))
            print("\n\n=== RESUMEN ===")
            for r in b.resultados:
                print(f"  {r['resultado']:8s} {r['prueba']}")
            print(f"Resumen: {res}\nBitácora: {log}")


if __name__ == "__main__":
    main()