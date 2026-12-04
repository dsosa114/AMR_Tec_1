#!/usr/bin/env python3
"""
PRUEBA EN BANCO — ¿CON QUÉ % DE ACELERADOR EMPIEZAN A GIRAR LAS RUEDAS?
======================================================================
Ruedas MOTRICES en el aire, carro firme sobre soportes, nadie junto a las ruedas,
deadman en la mano todo el tiempo.

Qué hace:
    1. Freno 0, volante al centro, marcha baja.
    2. Acelerador en escalones de --paso % (default 5) cada --dur s (default 3):
       50, 55, 60, ... hasta --vel-max (default 80, tope fijo 80).
    3. Cada escalón dura COMPLETO aunque el encoder detecte giro; solo se detiene
       antes si presionas Enter, hay una falla o las ruedas pasan --v-max.
       Al terminar: acelerador 0, freno 0 (las ruedas se detienen solas) y freno 100.
    4. Por escalón anota velocidad máxima y pulsos del encoder, y te dice en qué %
       el encoder vio giro por primera vez. CONFÍRMALO A LA VISTA: el encoder puede
       dar lecturas falsas.

Uso:
    python3 examples/prueba_banco_throttle.py
    python3 examples/prueba_banco_throttle.py --inicio 40 --vel-max 70
    python3 examples/prueba_banco_throttle.py --sin-watchdog-acepto      # firmware v3.1

Seguridad: Enter = deja de acelerar · Ctrl+C = paro seguro (freno 100) ·
paro seguro automático si las ruedas pasan --v-max m/s o se pierde el radio.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from prueba_banco_fase1 import LOG_DIR, verificar  # noqa: E402
from prueba_banco_longitudinal import FRENO_BLOQUEO, BancoLongitudinal  # noqa: E402

TOPE_THROTTLE = 80          # % — tope fijo en código; --vel-max no lo puede pasar (subido de 40/70: no giró)
UMBRAL_V = 0.05             # m/s: ruedas girando
UMBRAL_PULSOS = 100         # pulsos del encoder desde el inicio del escalón


class BancoThrottle(BancoLongitudinal):
    def __init__(self, hw, master, vel_max, v_max):
        super().__init__(hw, master, vel_max=min(vel_max, TOPE_THROTTLE), v_max=v_max)
        self.vel_max = int(min(vel_max, TOPE_THROTTLE))

    def tick(self):
        """Igual que BancoLongitudinal.tick, con el tope de esta prueba."""
        if self.hw.fault is not None:
            self.thr, self.freno = 0, 100
        c = self.cmd(self.sp)
        assert c.throttle_pct <= TOPE_THROTTLE and c.reverse == 0
        assert c.throttle_pct == 0 or c.brake_pct <= FRENO_BLOQUEO
        self._tick_base(c)
        v, _ = self.sens_vel()
        if v is not None:
            self.v_pico = max(self.v_pico, abs(v))
            if abs(v) > self.v_max and self.hw.fault is None:
                self.hw.emergency_stop()
                self.hw.fault = f"banco: ruedas a {v:.2f} m/s > {self.v_max:g} m/s (paro seguro)"

    def pulsos(self):
        s = self.tel().get("sens") or {}
        e = s.get("edad", -1)
        return s.get("pulsos") if e is not None and 0 <= e <= 500 else None

    def girando(self, p0):
        v, _ = self.sens_vel()
        p = self.pulsos()
        por_v = v is not None and abs(v) > UMBRAL_V
        por_p = p is not None and p0 is not None and abs(p - p0) > UMBRAL_PULSOS
        return por_v or por_p

    def rampa(self, inicio, paso, dur):
        filas, arranque = [], None
        sin_sensor = self.sens_vel()[0] is None and self.pulsos() is None
        if sin_sensor:
            print("\n    AVISO: no llega velocidad ni pulsos del encoder (sens). No se puede detectar el giro\n"
                  "    solo: presiona Enter en cuanto veas que las ruedas giran.")
        self.thr, self.freno, self.sp = 0, 0, self.c0
        self.esperar(timeout=1.0)                       # freno suelto antes de acelerar
        for v in range(inicio, self.vel_max + 1, paso):
            if self.hw.fault:
                break
            self.thr = v
            p0 = self.pulsos()
            vmax_paso, dp_max = 0.0, 0
            print(f"\n  acelerador {v} % ({dur:g} s completos) — Enter para detener la prueba")
            t_end = time.monotonic() + dur
            parado_por = None
            while time.monotonic() < t_end:
                k, txt = self.esperar(hasta=lambda: self.hw.fault is not None,
                                      timeout=min(0.1, max(0.0, t_end - time.monotonic())))
                vr, _ = self.sens_vel()
                if vr is not None:
                    vmax_paso = max(vmax_paso, abs(vr))
                p = self.pulsos()
                if p is not None and p0 is not None:
                    dp_max = max(dp_max, abs(p - p0))
                if k == "enter":
                    parado_por = "operador"
                    break
                if k == "evento":
                    parado_por = "falla"
                    break
            giro = vmax_paso > UMBRAL_V or dp_max > UMBRAL_PULSOS
            if giro and arranque is None:
                arranque = v
            tx = self.tel().get("tx") or {}
            fbv = ((self.tel().get("fb") or {}).get("vel") or {}).get("v")
            filas.append({"acel": v, "tx_vel": tx.get("vel"), "fb_vel": fbv,
                          "v_max_paso_ms": round(vmax_paso, 3), "pulsos_delta": dp_max,
                          "encoder_ve_giro": giro, "fin": parado_por or "completo"})
            print(f"\n    {v} %: tx.vel {tx.get('vel')}, fb.vel {fbv}, v máx {vmax_paso:.2f} m/s, "
                  f"pulsos +{dp_max} -> {'encoder VE giro' if giro else 'sin giro'}"
                  + (f" ({parado_por})" if parado_por else ""))
            if tx.get("vel") != v and not self.hw.fault:
                print(f"    AVISO: el Feather no aplica el acelerador (tx.vel={tx.get('vel')}, emg={tx.get('emg')}, "
                      f"brk={tx.get('brk')}): revisa freno en 0 y deadman.")
            if parado_por:
                break
        # dejar de acelerar: las ruedas se detienen solas (freno 0)
        self.thr, self.freno = 0, 0
        print("\n  Acelerador en 0: esperando a que las ruedas se detengan solas (máx. 15 s)...")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 15.0 and not self.hw.fault:
            self.esperar(timeout=0.3)
            vr, _ = self.sens_vel()
            if vr is not None and abs(vr) < 0.02 and time.monotonic() - t0 > 1.0:
                break
        t_paro = time.monotonic() - t0
        self.freno = 100
        self.esperar(timeout=1.0)
        return filas, arranque, round(t_paro, 2)


def main():
    ap = argparse.ArgumentParser(description="Banco: % de acelerador donde arrancan las ruedas")
    ap.add_argument("--puerto", default="/dev/interprete")
    ap.add_argument("--inicio", type=int, default=50, help="primer escalón [%%] (default 50)")
    ap.add_argument("--paso", type=int, default=5, help="incremento por escalón [%%]")
    ap.add_argument("--dur", type=float, default=3.0, help="segundos por escalón")
    ap.add_argument("--vel-max", type=int, default=80, help=f"último escalón [%%] (tope fijo {TOPE_THROTTLE})")
    ap.add_argument("--v-max", type=float, default=1.5, help="velocidad de ruedas que dispara paro [m/s]")
    ap.add_argument("--sin-watchdog-acepto", action="store_true", help="permite firmware v3.1 (sin watchdog)")
    a = ap.parse_args()
    a.paso = max(1, min(a.paso, 10))
    a.dur = max(1.0, min(a.dur, 5.0))

    ok, last = verificar(a.puerto)
    if not ok:
        print("No se corre: corrige lo marcado como FALTA.")
        sys.exit(1)
    if "wd" not in (last or {}) and not a.sin_watchdog_acepto:
        print("Firmware SIN watchdog serial: si la Jetson se congela con el acelerador puesto, el Feather lo mantiene.\n"
              "Flashea v3.3 o agrega --sin-watchdog-acepto.")
        sys.exit(1)
    rc = (last or {}).get("rc") or {}
    if rc.get("vel"):
        print(f"AVISO: el acelerador del CONTROL no está en cero (rc.vel={rc.get('vel')}). Bájalo a cero.")

    vm = min(a.vel_max, TOPE_THROTTLE)
    print("Antes de ACELERAR confirma:\n"
          "  - ruedas MOTRICES en el aire, carro firme sobre soportes y con calzas\n"
          "  - nadie junto a las ruedas ni debajo del carro; deadman en la mano; alguien junto al paro físico\n"
          f"  - escalones {a.inicio}, {a.inicio + a.paso}, ... hasta {vm} %, {a.dur:g} s cada uno, freno en 0\n"
          f"  - Enter = dejar de acelerar · Ctrl+C = paro seguro · paro automático si ruedas > {a.v_max:g} m/s")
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
    log = LOG_DIR / f"throttle_{stamp}.jsonl"
    hw = InterpreterSerial(P.hardware, link_params=LinkParams(log_path=str(log)))
    master = MasterController(P, hw)
    b, resultado = None, None
    try:
        hw.open()
        b = BancoThrottle(hw, master, a.vel_max, a.v_max)
        print(f"\nEnlace abierto. Bitácora: {log}")
        b.esperar(timeout=1.0)
        if b.tel().get("modo") != "SERIAL":
            print("\nEl Feather NO entró a modo SERIAL: pon el CH4 en -100 y vuelve a correr.")
            return
        if not b.marcha_baja():
            print(f"\nNo se pudo confirmar marcha BAJA (tx.hg={(b.tel().get('tx') or {}).get('hg')}). No se acelera.")
            return
        b.esperar(timeout=0.6)
        if hw.fault and "watchdog" in hw.fault:
            print("\n\nEl watchdog del Feather quedó disparado de la sesión anterior (normal con v3.3).")
        if hw.fault and not b.estado_limpio("arranque"):
            return
        fbv = ((b.tel().get("fb") or {}).get("vel") or {}).get("edad", -1)
        if fbv is None or fbv < 0 or fbv > 1000:
            print(f"\n    AVISO: el nodo del TREN MOTRIZ no responde (fb.vel edad {fbv} ms): revisa su "
                  "alimentación y CAN antes de acelerar.")
        k, txt = b.pedir("Enter para empezar la rampa ('q' + Enter para salir).")
        if txt == "q":
            return
        filas, arranque, t_paro = b.rampa(a.inicio, a.paso, a.dur)
        resultado = {"escalones": filas, "arranque_pct": arranque, "t_paro_solo_s": t_paro,
                     "falla": hw.fault, "pico_ms": round(b.v_pico, 3)}
    except KeyboardInterrupt:
        print("\nCtrl+C: paro seguro.")
    finally:
        try:
            hw.close()
        except Exception:
            pass
        if resultado is not None:
            res = LOG_DIR / f"throttle_{stamp}_resumen.json"
            res.write_text(json.dumps(resultado, indent=2, ensure_ascii=False))
            print("\n\n=== RESULTADO ===")
            if resultado["arranque_pct"] is not None:
                print(f"  El encoder vio giro por primera vez con {resultado['arranque_pct']} % de acelerador.")
                print("  CONFÍRMALO con lo que vieron: si las ruedas no giraron, son lecturas falsas del encoder.")
            else:
                print(f"  El encoder no vio giro hasta {filas[-1]['acel'] if filas else '-'} %."
                      + (f" Falla: {resultado['falla']}" if resultado['falla'] else ""))
            for f in resultado["escalones"]:
                print(f"    {f['acel']:3d} %: v máx {f['v_max_paso_ms']} m/s, pulsos +{f['pulsos_delta']}, "
                      f"{'giro' if f['encoder_ve_giro'] else '-'}")
            print(f"  Tiempo hasta detenerse solas: {t_paro} s; velocidad pico {resultado['pico_ms']} m/s.")
            print(f"Resumen: {res}\nBitácora: {log}")


if __name__ == "__main__":
    main()